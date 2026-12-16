"""ROS 2 active-vision person follower node.

Fuses:
  - /follow/detections      (from person_detector_node on /mono_cam/*)
  - /gimbal/joint_states    (2-DOF pan/tilt joint angles from base_node)
  - /odometry/filtered      (EKF odom for world-frame Kalman tracking & wz feedforward)
  - /scan                   (MS200 360° lidar for all-angle range + reactive sidestep)
  - /camera/depth/image_raw (Gemini 2 depth for Tier-1 forward range)
  - /joy                    (immediate manual-override safety yield)

Publishes:
  - /gimbal/cmd             (mentorpi_msgs/Gimbal)
  - /cmd_vel                (geometry_msgs/Twist — still guarded by base_node obstacle_guard)
  - /follow/status          (std_msgs/String, JSON telemetry for Foxglove / Web UI)

Services:
  - /follow/enable          (std_srvs/SetBool) — pause/resume following
  - /follow/reset           (std_srvs/Trigger) — drop target lock & re-acquire
"""
from __future__ import annotations

import json
import math
import time
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, JointState, Joy, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from mentorpi_msgs.msg import Gimbal, PersonDetectionArray
from .controller import DualLoopFollowController
from .range_fusion import RangeFusion
from .tracker import PersonTracker
from .types import Detection2D, FollowState, LaserScanData, OdomPose


def _yaw_from_quat(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class PersonFollowerNode(Node):
    def __init__(self):
        super().__init__('person_follower')

        # Topics & lifecycle
        self.declare_parameter('auto_enable', True)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('detections_topic', '/follow/detections')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('use_gemini_depth', True)
        self.declare_parameter('gimbal_joint_topic', '/gimbal/joint_states')
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('joy_rb_button', 5)
        self.declare_parameter('manual_override_hold_s', 2.0)
        self.declare_parameter('detection_timeout_s', 0.4)
        self.declare_parameter('sensor_timeout_s', 1.0)

        # Camera intrinsics & range fusion
        self.declare_parameter('mono_fx_px', 520.0)
        self.declare_parameter('mono_fy_px', 520.0)
        self.declare_parameter('depth_fx', 518.6)
        self.declare_parameter('depth_cx', 317.2)
        self.declare_parameter('lidar_offset_x_m', -0.052)

        # Tracker
        self.declare_parameter('acquire_frames', 3)
        self.declare_parameter('coast_timeout_s', 1.2)
        self.declare_parameter('search_timeout_s', 5.0)
        self.declare_parameter('max_assoc_dist_m', 1.35)
        self.declare_parameter('min_appearance_sim', 0.42)

        # Gimbal servo
        self.declare_parameter('gimbal_yaw_center_deg', 90.0)
        self.declare_parameter('gimbal_pitch_center_deg', 90.0)
        self.declare_parameter('gimbal_yaw_sign', 1.0)
        self.declare_parameter('gimbal_pitch_sign', 1.0)
        self.declare_parameter('gimbal_yaw_min_deg', 15.0)
        self.declare_parameter('gimbal_yaw_max_deg', 165.0)
        self.declare_parameter('gimbal_pitch_min_deg', 55.0)
        self.declare_parameter('gimbal_pitch_max_deg', 135.0)
        self.declare_parameter('gimbal_kp_yaw_deg', 16.0)
        self.declare_parameter('gimbal_kp_pitch_deg', 12.0)
        self.declare_parameter('gimbal_target_ey', -0.10)
        self.declare_parameter('gimbal_ff_gain', 0.85)

        # Chassis follower
        self.declare_parameter('target_distance_m', 1.05)
        self.declare_parameter('distance_deadband_m', 0.15)
        self.declare_parameter('retreat_distance_m', 0.60)
        self.declare_parameter('allow_retreat', True)
        self.declare_parameter('kp_linear', 0.55)
        self.declare_parameter('kp_angular', 1.25)
        self.declare_parameter('strafe_gain', 0.0)
        self.declare_parameter('max_linear_vel', 0.35)
        self.declare_parameter('max_angular_vel', 1.1)
        self.declare_parameter('enable_reactive_sidestep', True)

        p = self.get_parameter
        self._det_timeout = float(p('detection_timeout_s').value)
        self._sensor_timeout = float(p('sensor_timeout_s').value)
        self._override_hold = float(p('manual_override_hold_s').value)
        self._joy_rb_button = int(p('joy_rb_button').value)

        self._range_fusion = RangeFusion(
            depth_fx=float(p('depth_fx').value),
            depth_cx=float(p('depth_cx').value),
            lidar_offset_x_m=float(p('lidar_offset_x_m').value),
            mono_fy_px=float(p('mono_fy_px').value),
        )
        self._tracker = PersonTracker(
            self._range_fusion,
            mono_fx_px=float(p('mono_fx_px').value),
            acquire_frames=int(p('acquire_frames').value),
            coast_timeout_s=float(p('coast_timeout_s').value),
            search_timeout_s=float(p('search_timeout_s').value),
            max_assoc_dist_m=float(p('max_assoc_dist_m').value),
            min_appearance_sim=float(p('min_appearance_sim').value),
        )
        self._controller = DualLoopFollowController(
            gimbal_yaw_center_deg=float(p('gimbal_yaw_center_deg').value),
            gimbal_pitch_center_deg=float(p('gimbal_pitch_center_deg').value),
            gimbal_yaw_sign=float(p('gimbal_yaw_sign').value),
            gimbal_pitch_sign=float(p('gimbal_pitch_sign').value),
            gimbal_yaw_min_deg=float(p('gimbal_yaw_min_deg').value),
            gimbal_yaw_max_deg=float(p('gimbal_yaw_max_deg').value),
            gimbal_pitch_min_deg=float(p('gimbal_pitch_min_deg').value),
            gimbal_pitch_max_deg=float(p('gimbal_pitch_max_deg').value),
            gimbal_kp_yaw_deg=float(p('gimbal_kp_yaw_deg').value),
            gimbal_kp_pitch_deg=float(p('gimbal_kp_pitch_deg').value),
            gimbal_target_ey=float(p('gimbal_target_ey').value),
            gimbal_ff_gain=float(p('gimbal_ff_gain').value),
            target_distance_m=float(p('target_distance_m').value),
            distance_deadband_m=float(p('distance_deadband_m').value),
            retreat_distance_m=float(p('retreat_distance_m').value),
            allow_retreat=bool(p('allow_retreat').value),
            kp_linear=float(p('kp_linear').value),
            kp_angular=float(p('kp_angular').value),
            strafe_gain=float(p('strafe_gain').value),
            max_linear_vel=float(p('max_linear_vel').value),
            max_angular_vel=float(p('max_angular_vel').value),
            enable_reactive_sidestep=bool(p('enable_reactive_sidestep').value),
        )

        # Latest sensor caches
        self._odom = OdomPose(0.0, 0.0, 0.0, 0.0, 0.0)
        self._odom_t = 0.0
        self._scan: Optional[LaserScanData] = None
        self._depth_m: Optional[np.ndarray] = None
        self._depth_t = 0.0
        self._gimbal_yaw_rad = 0.0
        self._latest_dets: list[Detection2D] = []
        self._latest_det_t = 0.0
        self._manual_override_until = 0.0
        self._last_tick = time.monotonic()
        self._last_status_pub = 0.0

        # Publishers
        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._gimbal_pub = self.create_publisher(Gimbal, '/gimbal/cmd', 10)
        self._status_pub = self.create_publisher(
            String,
            '/follow/status',
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )

        # Subscriptions
        self.create_subscription(
            PersonDetectionArray, str(p('detections_topic').value), self._det_cb, 5)
        self.create_subscription(
            Odometry, str(p('odom_topic').value), self._odom_cb, 10)
        self.create_subscription(
            LaserScan, str(p('scan_topic').value), self._scan_cb, qos_profile_sensor_data)
        if bool(p('use_gemini_depth').value):
            self.create_subscription(
                Image, str(p('depth_topic').value), self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(
            JointState, str(p('gimbal_joint_topic').value), self._gimbal_js_cb, 10)
        self.create_subscription(
            Joy, str(p('joy_topic').value), self._joy_cb, 10)

        # Services
        self.create_service(SetBool, '/follow/enable', self._enable_cb)
        self.create_service(Trigger, '/follow/reset', self._reset_cb)

        self._enabled = bool(p('auto_enable').value)
        if self._enabled:
            self._tracker.start()

        rate_hz = max(5.0, float(p('control_rate_hz').value))
        self.create_timer(1.0 / rate_hz, self._control_tick)
        self.get_logger().info(
            f'person_follower ready (auto_enable={self._enabled}, rate={rate_hz:.0f}Hz)')

    # ------- subscriptions -------

    def _det_cb(self, msg: PersonDetectionArray):
        dets = []
        w = int(msg.image_width) or 640
        h = int(msg.image_height) or 480
        for d in msg.detections:
            app = np.array(d.appearance, dtype=np.float32) if len(d.appearance) > 0 else None
            dets.append(Detection2D(
                x_min=float(d.x_min), y_min=float(d.y_min),
                x_max=float(d.x_max), y_max=float(d.y_max),
                score=float(d.score),
                img_w=w, img_h=h,
                appearance=app,
            ))
        self._latest_dets = dets
        self._latest_det_t = time.monotonic()

    def _odom_cb(self, msg: Odometry):
        now = time.monotonic()
        pose = msg.pose.pose
        self._odom = OdomPose(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=_yaw_from_quat(pose.orientation),
            wz=float(msg.twist.twist.angular.z),
            stamp=now,
        )
        self._odom_t = now

    def _scan_cb(self, msg: LaserScan):
        self._scan = LaserScanData(
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
            ranges=np.asarray(msg.ranges, dtype=np.float32),
            stamp=time.monotonic(),
        )

    def _depth_cb(self, msg: Image):
        # Decode 16UC1 (millimeters) or 32FC1 (meters) directly without cv_bridge overhead
        if msg.encoding == '16UC1':
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            self._depth_m = arr.astype(np.float32) * 0.001
            self._depth_t = time.monotonic()
        elif msg.encoding == '32FC1':
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            self._depth_m = arr
            self._depth_t = time.monotonic()

    def _gimbal_js_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name == 'gimbal_yaw_joint':
                self._gimbal_yaw_rad = float(pos)
                break

    def _joy_cb(self, msg: Joy):
        # Any significant stick deflection (axes 0,1,3,4 on Xbox360; skip triggers 2,5)
        # or RB button hold yields control to human operator.
        stick_axes = [msg.axes[i] for i in (0, 1, 3, 4) if i < len(msg.axes)]
        active_stick = any(abs(a) > 0.15 for a in stick_axes)
        rb_held = len(msg.buttons) > self._joy_rb_button and bool(msg.buttons[self._joy_rb_button])
        if active_stick or rb_held:
            self._manual_override_until = time.monotonic() + self._override_hold

    # ------- services -------

    def _enable_cb(self, req: SetBool.Request, res: SetBool.Response):
        self._enabled = bool(req.data)
        if self._enabled:
            self._tracker.start()
            res.message = 'person following enabled'
        else:
            self._tracker.stop()
            self._stop_base_and_center()
            res.message = 'person following paused'
        res.success = True
        return res

    def _reset_cb(self, _req: Trigger.Request, res: Trigger.Response):
        self._tracker.reset()
        g = self._controller.reset()
        self._publish_gimbal(g.yaw_deg, g.pitch_deg)
        self._publish_twist(0.0, 0.0, 0.0)
        res.success = True
        res.message = 'target lock reset'
        return res

    # ------- main control loop -------

    def _control_tick(self):
        now = time.monotonic()
        dt = max(0.005, min(0.25, now - self._last_tick))
        self._last_tick = now

        if not self._enabled:
            return

        if now < self._manual_override_until:
            # Yield cleanly to teleop without fighting /cmd_vel or /gimbal/cmd
            self._publish_status(now, state='manual_override')
            return

        dets = self._latest_dets if (now - self._latest_det_t) <= self._det_timeout else []
        scan = self._scan if (self._scan is not None and (now - self._scan.stamp) <= self._sensor_timeout) else None
        depth = self._depth_m if (self._depth_m is not None and (now - self._depth_t) <= self._sensor_timeout) else None

        est = self._tracker.step(
            now,
            dets,
            self._odom,
            self._gimbal_yaw_rad,
            depth_image_m=depth,
            scan=scan,
        )
        gimbal_cmd, chassis_cmd = self._controller.compute(
            est, dt, robot_wz_rad=self._odom.wz, scan=scan,
        )

        self._publish_gimbal(gimbal_cmd.yaw_deg, gimbal_cmd.pitch_deg)
        self._publish_twist(chassis_cmd.vx, chassis_cmd.vy, chassis_cmd.wz)
        self._publish_status(
            now,
            state=est.state.value,
            bearing_deg=round(math.degrees(est.bearing_base_rad), 1),
            distance_m=round(est.distance_m, 2),
            range_source=est.range_source,
            gimbal_yaw_deg=round(gimbal_cmd.yaw_deg, 1),
            gimbal_pitch_deg=round(gimbal_cmd.pitch_deg, 1),
            vx=round(chassis_cmd.vx, 2),
            vy=round(chassis_cmd.vy, 2),
            wz=round(chassis_cmd.wz, 2),
        )

    def _publish_twist(self, vx: float, vy: float, wz: float):
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.angular.z = float(wz)
        self._cmd_pub.publish(t)

    def _publish_gimbal(self, yaw_deg: float, pitch_deg: float):
        g = Gimbal()
        g.yaw = float(yaw_deg)
        g.pitch = float(pitch_deg)
        self._gimbal_pub.publish(g)

    def _publish_status(self, now: float, **fields):
        if now - self._last_status_pub < 0.2:  # 5 Hz telemetry
            return
        self._last_status_pub = now
        self._status_pub.publish(String(data=json.dumps(fields)))

    def _stop_base_and_center(self):
        try:
            self._publish_twist(0.0, 0.0, 0.0)
            g = self._controller.reset()
            self._publish_gimbal(g.yaw_deg, g.pitch_deg)
        except Exception:
            pass

    def shutdown(self):
        self._stop_base_and_center()


def main(args=None):
    rclpy.init(args=args)
    node = PersonFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
