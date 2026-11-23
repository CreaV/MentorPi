"""ROS 2 person detector node for active-vision following.

Decoupled from tracking/control so it can run either:
  - Locally on Pi 5 (subscribing to /mono_cam/image_raw, ~15-20 FPS with YOLO11n ONNX), OR
  - Remotely on a LAN GPU host (subscribing to /mono_cam/image_raw/compressed)
    while publishing compact /follow/detections back to Pi 5.
"""
from __future__ import annotations

import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import CompressedImage, Image

from mentorpi_msgs.msg import PersonDetection, PersonDetectionArray
from .detectors import build_detector


class PersonDetectorNode(Node):
    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('image_topic', '/mono_cam/image_raw')
        self.declare_parameter('use_compressed', False)
        self.declare_parameter('detections_topic', '/follow/detections')
        self.declare_parameter('debug_image_topic', '/follow/debug_image')
        self.declare_parameter('publish_debug_image', False)
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('model_path', '')
        self.declare_parameter('input_size', 320)
        self.declare_parameter('conf_threshold', 0.42)
        self.declare_parameter('num_threads', 2)
        self.declare_parameter('max_fps', 15.0)

        p = self.get_parameter
        self._bridge = CvBridge()
        self._use_compressed = bool(p('use_compressed').value)
        self._pub_debug = bool(p('publish_debug_image').value)
        self._min_period = 1.0 / max(1.0, float(p('max_fps').value))
        self._last_infer = 0.0

        self._detector = build_detector(
            backend=str(p('backend').value),
            model_path=str(p('model_path').value),
            input_size=int(p('input_size').value),
            conf_threshold=float(p('conf_threshold').value),
            num_threads=int(p('num_threads').value),
        )
        self.get_logger().info(f'Person detector initialized: backend={self._detector.name}')

        self._det_pub = self.create_publisher(
            PersonDetectionArray, str(p('detections_topic').value), 10)
        self._debug_pub = self.create_publisher(
            Image, str(p('debug_image_topic').value), 2)

        image_topic = str(p('image_topic').value)
        if self._use_compressed:
            self.create_subscription(
                CompressedImage, image_topic, self._compressed_cb, qos_profile_sensor_data)
        else:
            self.create_subscription(
                Image, image_topic, self._image_cb, qos_profile_sensor_data)
        self.get_logger().info(
            f'Subscribed to {image_topic} (compressed={self._use_compressed})')

    def _image_cb(self, msg: Image):
        now = time.monotonic()
        if now - self._last_infer < self._min_period:
            return
        self._last_infer = now
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self._process_frame(frame, msg.header)

    def _compressed_cb(self, msg: CompressedImage):
        now = time.monotonic()
        if now - self._last_infer < self._min_period:
            return
        self._last_infer = now
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if frame is not None:
            self._process_frame(frame, msg.header)

    def _process_frame(self, frame: np.ndarray, header):
        h, w = frame.shape[:2]
        dets = self._detector.detect(frame)

        out = PersonDetectionArray()
        out.header = header
        out.image_width = int(w)
        out.image_height = int(h)
        for d in dets:
            m = PersonDetection()
            m.x_min = float(d.x_min)
            m.y_min = float(d.y_min)
            m.x_max = float(d.x_max)
            m.y_max = float(d.y_max)
            m.score = float(d.score)
            if d.appearance is not None:
                m.appearance = [float(v) for v in d.appearance]
            out.detections.append(m)
        self._det_pub.publish(out)

        # Only annotate & publish debug image when enabled and someone is watching
        if self._pub_debug and self._debug_pub.get_subscription_count() > 0:
            vis = frame.copy()
            for d in dets:
                cv2.rectangle(
                    vis,
                    (int(d.x_min), int(d.y_min)),
                    (int(d.x_max), int(d.y_max)),
                    (0, 220, 80), 2,
                )
                cv2.putText(
                    vis, f'{d.score:.2f}', (int(d.x_min), max(16, int(d.y_min) - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 80), 2,
                )
            dbg = self._bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            dbg.header = header
            self._debug_pub.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
