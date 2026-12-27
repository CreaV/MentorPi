"""Self-contained 2D autonomous navigation node for MentorPi.

Subscribes:
  - /map & /rtabmap/grid_map  (nav_msgs/msg/OccupancyGrid; uses freshest active map)
  - /scan                     (sensor_msgs/msg/LaserScan, SensorDataQoS)
  - /odometry/filtered        (nav_msgs/msg/Odometry)
  - /tf, /tf_static           (tf2_msgs/msg/TFMessage; composes map->odom + odom->base_link)
  - /joy                      (sensor_msgs/msg/Joy; immediate manual-override cancel)
  - /goal_pose                (geometry_msgs/msg/PoseStamped)
  - /nav/command              (std_msgs/msg/String JSON commands)

Services:
  - /nav/cancel               (std_srvs/srv/Trigger)
  - /nav/pause                (std_srvs/srv/SetBool)

Publishes:
  - /cmd_vel                  (geometry_msgs/msg/Twist; ONLY when actively navigating + stop-burst)
  - /nav/plan                 (nav_msgs/msg/Path, frame_id='map', transient_local)
  - /nav/status               (std_msgs/msg/String JSON matching NavStatusTelemetry, transient_local)
  - /nav/waypoints            (std_msgs/msg/String JSON {"waypoints": [...]}, transient_local)

All navigation state-machine logic lives in :class:`NavigationEngine` with ``rclpy``
guarded so closed-loop simulation tests run on macOS without ROS 2 installed.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import time
from typing import Any, Callable, Sequence

from .follower import (
    DEFAULT_ACCEL_LIMIT_ANGULAR,
    DEFAULT_ACCEL_LIMIT_LINEAR,
    DEFAULT_LOOKAHEAD_DIST,
    DEFAULT_MAX_ANGULAR_VEL,
    DEFAULT_MAX_LINEAR_VEL,
    DEFAULT_XY_GOAL_TOLERANCE,
    DEFAULT_YAW_GOAL_TOLERANCE,
    HolonomicPathFollower,
)
from .planner import (
    Costmap2D,
    DEFAULT_INFLATION_RADIUS_M,
    DEFAULT_LIDAR_OFFSET_X_M,
    DEFAULT_OCCUPIED_THRESHOLD,
    DEFAULT_ROBOT_RADIUS_M,
    DEFAULT_SNAP_RADIUS_M,
    LaserScan2D,
    OccupancyGrid2D,
    Pose2D,
    is_path_blocked,
    normalize_angle,
    plan_path,
)
from .waypoint_store import DEFAULT_WAYPOINTS_PATH, WaypointStore

try:
    import rclpy
    from rclpy.node import Node as _RosNode
    from rclpy.qos import (
        DurabilityPolicy,
        QoSProfile,
        ReliabilityPolicy,
        qos_profile_sensor_data,
    )
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from sensor_msgs.msg import Joy, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from tf2_msgs.msg import TFMessage
except ImportError:  # pragma: no cover - allows pure-Python unit tests without ROS 2
    rclpy = None
    _RosNode = object
    DurabilityPolicy = None
    QoSProfile = None
    ReliabilityPolicy = None
    qos_profile_sensor_data = None
    PoseStamped = None
    Twist = None
    OccupancyGrid = None
    Odometry = None
    NavPath = None
    Joy = None
    LaserScan = None
    String = None
    SetBool = None
    Trigger = None
    TFMessage = None


ACTIVE_STATES = frozenset({'planning', 'navigating', 'replanning', 'paused'})
_MAP_MODES = frozenset({'slam_2d', 'loc_2d', 'slam_3d', 'loc_3d'})
STOP_BURST_PACKETS = 4
DEFAULT_CONTROL_RATE_HZ = 20.0
DEFAULT_MAX_REPLAN_ATTEMPTS = 3
DEFAULT_REPLAN_CHECK_INTERVAL_S = 0.25
DEFAULT_REPLAN_COOLDOWN_S = 0.60
DEFAULT_BLOCK_LOOKAHEAD_M = 2.0
DEFAULT_TF_TIMEOUT_S = 10.0
DEFAULT_SCAN_TIMEOUT_S = 1.5
DEFAULT_MIN_MAP_REBUILD_INTERVAL_S = 2.0
DEFAULT_JOY_DEADZONE = 0.15
JOYSTICK_DEVICE = '/dev/input/js0'


def detect_joystick_stick_axes(
    joystick_device: str = JOYSTICK_DEVICE,
    sysfs_root: Path | str = Path('/sys/class/input'),
) -> tuple[int, int, int, int]:
    """Return default ``(axis_lx, axis_ly, axis_rx, axis_ry)`` matching ``base.launch.py``."""
    device_id = Path(sysfs_root) / Path(joystick_device).name / 'device' / 'id'
    try:
        vendor = (device_id / 'vendor').read_text(encoding='utf-8').strip().lower()
        product = (device_id / 'product').read_text(encoding='utf-8').strip().lower()
    except OSError:
        return (0, 1, 3, 4)

    if (vendor, product) == ('2563', '0575'):
        # Linux joydev on USB 2563:0575: ABS_X, ABS_Y, ABS_Z (RX), ABS_RZ (RY), HAT0X, HAT0Y.
        return (0, 1, 2, 3)
    return (0, 1, 3, 4)


def is_joy_stick_active(
    axes: Sequence[float],
    stick_axes: Sequence[int],
    deadzone: float = DEFAULT_JOY_DEADZONE,
) -> bool:
    """Return True if any configured joystick stick axis exceeds ``deadzone``."""
    return any(
        abs(float(axes[idx])) > deadzone
        for idx in stick_axes
        if 0 <= idx < len(axes)
    )


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny, cosy)


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def compose_pose2d(parent_to_child: Pose2D, child_pose: Pose2D) -> Pose2D:
    """Compose ``T_parent_child * T_child_target`` in SE(2)."""
    c = math.cos(parent_to_child.yaw)
    s = math.sin(parent_to_child.yaw)
    return Pose2D(
        x=parent_to_child.x + c * child_pose.x - s * child_pose.y,
        y=parent_to_child.y + s * child_pose.x + c * child_pose.y,
        yaw=normalize_angle(parent_to_child.yaw + child_pose.yaw),
    )


def _strip_frame(frame_id: str) -> str:
    return frame_id.lstrip('/').strip()


@dataclass(frozen=True)
class NavGoal:
    """Target waypoint in ``map`` frame."""

    pose: Pose2D
    name: str | None = None
    waypoint_id: str | None = None


@dataclass(frozen=True)
class StepResult:
    """Per-tick output emitted by :class:`NavigationEngine.step`."""

    cmd_vel: tuple[float, float, float] | None
    status_changed: bool
    plan_changed: bool


class NavigationEngine:
    """Pure-Python 2D navigation state machine (ROS-free and deterministic for tests)."""

    def __init__(
        self,
        *,
        waypoint_store: WaypointStore | None = None,
        robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
        inflation_radius_m: float = DEFAULT_INFLATION_RADIUS_M,
        occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD,
        snap_radius_m: float = DEFAULT_SNAP_RADIUS_M,
        allow_unknown: bool = False,
        max_linear_vel: float = DEFAULT_MAX_LINEAR_VEL,
        max_angular_vel: float = DEFAULT_MAX_ANGULAR_VEL,
        accel_limit_linear: float = DEFAULT_ACCEL_LIMIT_LINEAR,
        accel_limit_angular: float = DEFAULT_ACCEL_LIMIT_ANGULAR,
        lookahead_dist: float = DEFAULT_LOOKAHEAD_DIST,
        xy_goal_tolerance: float = DEFAULT_XY_GOAL_TOLERANCE,
        yaw_goal_tolerance: float = DEFAULT_YAW_GOAL_TOLERANCE,
        max_replan_attempts: int = DEFAULT_MAX_REPLAN_ATTEMPTS,
        replan_check_interval_s: float = DEFAULT_REPLAN_CHECK_INTERVAL_S,
        replan_cooldown_s: float = DEFAULT_REPLAN_COOLDOWN_S,
        block_lookahead_m: float = DEFAULT_BLOCK_LOOKAHEAD_M,
        tf_timeout_s: float = DEFAULT_TF_TIMEOUT_S,
        scan_timeout_s: float = DEFAULT_SCAN_TIMEOUT_S,
        min_map_rebuild_interval_s: float = DEFAULT_MIN_MAP_REBUILD_INTERVAL_S,
        lidar_offset_x_m: float = DEFAULT_LIDAR_OFFSET_X_M,
        mono_clock_fn: Callable[[], float] | None = None,
        wall_clock_fn: Callable[[], float] | None = None,
    ) -> None:
        self._store = waypoint_store
        self._robot_radius_m = float(robot_radius_m)
        self._inflation_radius_m = float(inflation_radius_m)
        self._occupied_threshold = int(occupied_threshold)
        self._snap_radius_m = float(snap_radius_m)
        self._allow_unknown = bool(allow_unknown)
        self._max_replan_attempts = max(1, int(max_replan_attempts))
        self._replan_check_interval_s = float(replan_check_interval_s)
        self._replan_cooldown_s = float(replan_cooldown_s)
        self._block_lookahead_m = float(block_lookahead_m)
        self._tf_timeout_s = float(tf_timeout_s)
        self._scan_timeout_s = float(scan_timeout_s)
        self._min_map_rebuild_interval_s = max(0.0, float(min_map_rebuild_interval_s))
        self._lidar_offset_x_m = float(lidar_offset_x_m)
        self._lidar_offset_y_m = 0.0
        self._lidar_offset_yaw_rad = 0.0
        self._mono_clock = mono_clock_fn or time.monotonic
        self._wall_clock = wall_clock_fn or time.time

        self._follower = HolonomicPathFollower(
            max_linear_vel=max_linear_vel,
            max_angular_vel=max_angular_vel,
            accel_limit_linear=accel_limit_linear,
            accel_limit_angular=accel_limit_angular,
            lookahead_dist=lookahead_dist,
            xy_goal_tolerance=xy_goal_tolerance,
            yaw_goal_tolerance=yaw_goal_tolerance,
        )

        # Map & sensor state
        self._robot_mode: str = 'unknown'
        self._static_costmap: Costmap2D | None = None
        self._pending_grid: tuple[OccupancyGrid2D, str, float] | None = None
        self._last_costmap_build_t: float = -1e9
        self._map_topic: str | None = None
        self._map_stamp: float | None = None

        self._map_to_odom: Pose2D | None = None
        self._map_to_odom_t: float | None = None
        self._odom_pose: Pose2D | None = None
        self._odom_t: float | None = None
        self._direct_map_to_base: Pose2D | None = None
        self._direct_map_to_base_t: float | None = None

        self._scan: LaserScan2D | None = None
        self._scan_t: float | None = None

        # Mission state
        self._state: str = 'idle'
        self._waypoints: list[NavGoal] = []
        self._current_idx: int = 0
        self._loop: bool = False
        self._active_path: list[Pose2D] = []
        self._replan_count: int = 0
        self._distance_remaining_m: float | None = None
        self._eta_s: float | None = None
        self._message: str = ''

        # Timing & stop-burst state
        self._last_step_t: float | None = None
        self._last_block_check_t: float = -1e9
        self._last_replan_t: float = -1e9
        self._stop_burst_remaining: int = 0
        self._status_dirty: bool = True
        self._plan_dirty: bool = False

    # ------- Properties -------

    @property
    def state(self) -> str:
        return self._state

    @property
    def active_path(self) -> list[Pose2D]:
        return list(self._active_path)

    @property
    def map_ready(self) -> bool:
        return self._static_costmap is not None

    @property
    def map_topic(self) -> str | None:
        return self._map_topic

    @property
    def robot_mode(self) -> str:
        return self._robot_mode

    @property
    def waypoint_store(self) -> WaypointStore | None:
        return self._store

    def is_active(self) -> bool:
        return self._state in ACTIVE_STATES

    def tf_ready(self, now_s: float | None = None) -> bool:
        return self.get_robot_pose(now_s=now_s) is not None

    def get_robot_pose(self, now_s: float | None = None) -> Pose2D | None:
        now = self._mono_clock() if now_s is None else now_s
        if (
            self._map_to_odom is not None
            and self._odom_pose is not None
            and self._map_to_odom_t is not None
            and self._odom_t is not None
            and (now - self._map_to_odom_t) <= self._tf_timeout_s
            and (now - self._odom_t) <= self._tf_timeout_s
        ):
            return compose_pose2d(self._map_to_odom, self._odom_pose)

        if (
            self._direct_map_to_base is not None
            and self._direct_map_to_base_t is not None
            and (now - self._direct_map_to_base_t) <= self._tf_timeout_s
        ):
            return self._direct_map_to_base
        return None

    # ------- Sensor / Map Updates -------

    def set_lidar_extrinsic(self, x_m: float, y_m: float = 0.0, yaw_rad: float = 0.0) -> None:
        self._lidar_offset_x_m = float(x_m)
        self._lidar_offset_y_m = float(y_m)
        self._lidar_offset_yaw_rad = float(yaw_rad)

    def _rebuild_static_costmap(
        self,
        grid: OccupancyGrid2D,
        topic: str,
        now_s: float,
    ) -> None:
        was_ready = self._static_costmap is not None
        prev_topic = self._map_topic
        self._static_costmap = Costmap2D(
            grid,
            robot_radius_m=self._robot_radius_m,
            inflation_radius_m=self._inflation_radius_m,
            occupied_threshold=self._occupied_threshold,
            allow_unknown=self._allow_unknown,
        )
        self._pending_grid = None
        self._map_topic = topic
        self._map_stamp = now_s
        self._last_costmap_build_t = now_s
        if not was_ready or prev_topic != topic:
            self._status_dirty = True

    def _flush_pending_map(self) -> None:
        if self._pending_grid is None:
            return
        grid, topic, stamp = self._pending_grid
        self._rebuild_static_costmap(grid, topic, stamp)

    def update_map(
        self,
        grid: OccupancyGrid2D,
        topic: str = '/map',
        now_s: float | None = None,
    ) -> None:
        now = self._mono_clock() if now_s is None else now_s
        should_build_now = (
            self._static_costmap is None
            or topic != self._map_topic
            or self.is_active()
            or (now - self._last_costmap_build_t) >= self._min_map_rebuild_interval_s
        )
        if should_build_now:
            self._rebuild_static_costmap(grid, topic, now)
        else:
            self._pending_grid = (grid, topic, now)

    def handle_mode_change(self, mode: str) -> bool:
        """Handle supervisor ``/mode/status`` updates, clearing stale map/TF & stopping nav."""
        normalized = (mode or '').strip().lower() or 'unknown'
        prev_mode = self._robot_mode
        # Reset stale map/TF when entering idle/follow OR switching away from a map mode.
        # Do NOT reset on unknown/idle/follow -> map mode, because idle/follow already
        # cleared stale state and any map/TF present arrived from the newly spawned mode
        # during supervisor_node._start_mode()'s startup settle window.
        should_reset = normalized in ('idle', 'follow') or (
            prev_mode in _MAP_MODES and normalized != prev_mode
        )
        changed = False

        if should_reset:
            had_stale = (
                self._static_costmap is not None
                or self._pending_grid is not None
                or self._map_topic is not None
                or self._map_stamp is not None
                or self._map_to_odom is not None
                or self._direct_map_to_base is not None
            )
            if self.is_active():
                self.cancel(
                    f'模式切换至 {normalized}，导航已停止',
                    send_stop_burst=(normalized != 'follow'),
                )
                changed = True
            self._static_costmap = None
            self._pending_grid = None
            self._last_costmap_build_t = -1e9
            self._map_topic = None
            self._map_stamp = None
            self._map_to_odom = None
            self._map_to_odom_t = None
            self._direct_map_to_base = None
            self._direct_map_to_base_t = None
            if had_stale or normalized != prev_mode:
                self._status_dirty = True
                changed = True

        self._robot_mode = normalized
        return changed

    def update_map_to_odom(self, pose: Pose2D, now_s: float | None = None) -> None:
        now = self._mono_clock() if now_s is None else now_s
        was_tf_ready = self.tf_ready(now_s=now)
        self._map_to_odom = pose
        self._map_to_odom_t = now
        if not was_tf_ready and self.tf_ready(now_s=now):
            self._status_dirty = True

    def update_odom_pose(self, pose: Pose2D, now_s: float | None = None) -> None:
        now = self._mono_clock() if now_s is None else now_s
        was_tf_ready = self.tf_ready(now_s=now)
        self._odom_pose = pose
        self._odom_t = now
        if not was_tf_ready and self.tf_ready(now_s=now):
            self._status_dirty = True

    def update_direct_map_to_base(self, pose: Pose2D, now_s: float | None = None) -> None:
        now = self._mono_clock() if now_s is None else now_s
        was_tf_ready = self.tf_ready(now_s=now)
        self._direct_map_to_base = pose
        self._direct_map_to_base_t = now
        if not was_tf_ready and self.tf_ready(now_s=now):
            self._status_dirty = True

    def update_scan(self, scan: LaserScan2D, now_s: float | None = None) -> None:
        now = self._mono_clock() if now_s is None else now_s
        self._scan = scan
        self._scan_t = now

    def _fresh_scan(self, now_s: float) -> LaserScan2D | None:
        if (
            self._scan is not None
            and self._scan_t is not None
            and (now_s - self._scan_t) <= self._scan_timeout_s
        ):
            return self._scan
        return None

    # ------- Mission Commands -------

    def start_goal(
        self,
        pose: Pose2D,
        *,
        name: str | None = None,
        waypoint_id: str | None = None,
        now_s: float | None = None,
    ) -> bool:
        return self.start_waypoints(
            [NavGoal(pose=pose, name=name, waypoint_id=waypoint_id)],
            loop=False,
            now_s=now_s,
        )

    def start_waypoints(
        self,
        waypoints: Sequence[NavGoal],
        *,
        loop: bool = False,
        now_s: float | None = None,
    ) -> bool:
        now = self._mono_clock() if now_s is None else now_s
        self._flush_pending_map()
        was_driving = self._state == 'navigating'
        if not waypoints:
            self._fail('航点列表为空', trigger_stop=was_driving)
            return False

        self._waypoints = list(waypoints)
        self._current_idx = 0
        self._loop = bool(loop)
        self._replan_count = 0
        self._last_step_t = now

        if self._static_costmap is None:
            self._fail('地图未就绪，请先启动 2D/3D 建图或定位模式', trigger_stop=was_driving)
            return False
        if self.get_robot_pose(now_s=now) is None:
            self._fail('定位 TF 未就绪 (等待 map→odom)', trigger_stop=was_driving)
            return False

        return self._plan_current_goal(now_s=now, is_replan=False, was_driving=was_driving)

    def cancel(
        self,
        reason: str = '导航已取消',
        *,
        send_stop_burst: bool = True,
    ) -> tuple[bool, str]:
        was_active = self.is_active()
        self._follower.reset()
        self._active_path = []
        self._plan_dirty = True
        self._waypoints = []
        self._current_idx = 0
        self._loop = False
        self._distance_remaining_m = None
        self._eta_s = None
        self._replan_count = 0
        if was_active:
            self._state = 'canceled'
            self._message = reason
            self._stop_burst_remaining = STOP_BURST_PACKETS if send_stop_burst else 0
            self._status_dirty = True
            return True, reason
        self._stop_burst_remaining = 0
        return True, 'no active navigation'

    def handle_manual_override(self) -> bool:
        """Immediately yield control to manual joystick without emitting zero stop-burst."""
        if not self.is_active():
            return False
        self.cancel('手动遥控接管，导航已取消', send_stop_burst=False)
        return True

    def set_paused(self, paused: bool, now_s: float | None = None) -> tuple[bool, str]:
        now = self._mono_clock() if now_s is None else now_s
        if paused:
            if self._state == 'paused':
                return True, 'already paused'
            if self._state not in ('planning', 'navigating', 'replanning'):
                return False, f'cannot pause in state {self._state}'
            was_driving = self._state == 'navigating'
            self._state = 'paused'
            self._message = '导航已暂停'
            self._follower.reset_velocity()
            self._stop_burst_remaining = STOP_BURST_PACKETS if was_driving else 0
            self._status_dirty = True
            return True, 'navigation paused'

        if self._state != 'paused':
            return False, f'cannot resume in state {self._state}'
        if not self._waypoints or self._current_idx >= len(self._waypoints):
            self._fail('无待继续的航点', trigger_stop=False)
            return False, 'no waypoints to resume'
        self._last_step_t = now
        ok = self._plan_current_goal(now_s=now, is_replan=False, was_driving=False)
        return (ok, 'navigation resumed' if ok else self._message)

    def skip_waypoint(self, now_s: float | None = None) -> bool:
        now = self._mono_clock() if now_s is None else now_s
        if not self.is_active() or not self._waypoints:
            return False
        was_driving = self._state == 'navigating'
        if self._current_idx + 1 < len(self._waypoints):
            self._current_idx += 1
        elif self._loop and len(self._waypoints) > 1:
            self._current_idx = 0
        else:
            self.cancel('已跳过最后一个航点', send_stop_burst=was_driving)
            return True
        self._replan_count = 0
        return self._plan_current_goal(now_s=now, is_replan=False, was_driving=was_driving)

    def handle_command_json(
        self,
        raw_text: str,
        now_s: float | None = None,
    ) -> tuple[bool, str, bool]:
        """Handle ``/nav/command`` JSON string.

        Returns ``(ok, message, waypoints_changed)``.
        """
        try:
            payload = json.loads(raw_text)
        except json.JSONDecodeError as exc:
            return False, f'invalid json: {exc}', False

        if not isinstance(payload, dict):
            return False, 'command payload must be a JSON object', False

        action = str(
            payload.get('action') or payload.get('cmd') or payload.get('type') or ''
        ).strip()

        if action == 'navigate_waypoints':
            raw_wps = payload.get('waypoints')
            if not isinstance(raw_wps, list) or not raw_wps:
                self._fail('navigate_waypoints 缺少有效航点', trigger_stop=self._state == 'navigating')
                return False, 'missing waypoints list', False
            goals: list[NavGoal] = []
            for item in raw_wps:
                if not isinstance(item, dict):
                    continue
                try:
                    x = float(item['x'])
                    y = float(item['y'])
                    yaw = float(item.get('yaw', 0.0))
                except (KeyError, TypeError, ValueError):
                    return False, f'invalid waypoint entry: {item!r}', False
                if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
                    return False, f'non-finite waypoint entry: {item!r}', False
                name = str(item['name']).strip() if item.get('name') else None
                wp_id = str(item['id']).strip() if item.get('id') else None
                goals.append(NavGoal(pose=Pose2D(x, y, normalize_angle(yaw)), name=name, waypoint_id=wp_id))
            if not goals:
                return False, 'no valid waypoints provided', False
            ok = self.start_waypoints(goals, loop=bool(payload.get('loop', False)), now_s=now_s)
            return ok, self._message, False

        if action == 'skip_waypoint':
            ok = self.skip_waypoint(now_s=now_s)
            return ok, self._message if ok else 'no active navigation to skip', False

        if action == 'manual_override':
            overridden = self.handle_manual_override()
            return (
                True,
                self._message if overridden else 'no active navigation',
                False,
            )

        if action == 'save_waypoint':
            if self._store is None:
                return False, 'waypoint store unavailable', False
            wp_obj = payload.get('waypoint') if isinstance(payload.get('waypoint'), dict) else payload
            try:
                saved = self._store.save_waypoint(
                    name=str(wp_obj.get('name', '')),
                    x=wp_obj.get('x'),
                    y=wp_obj.get('y'),
                    yaw=wp_obj.get('yaw', 0.0),
                    waypoint_id=wp_obj.get('id'),
                    created_at=wp_obj.get('created_at'),
                )
            except (ValueError, OSError) as exc:
                return False, f'save_waypoint failed: {exc}', False
            return True, f"saved waypoint {saved['name']}", True

        if action == 'delete_waypoint':
            if self._store is None:
                return False, 'waypoint store unavailable', False
            wp_id = str(payload.get('id') or payload.get('waypoint_id') or '').strip()
            deleted = self._store.delete_waypoint(wp_id)
            return deleted, ('deleted waypoint' if deleted else f'waypoint not found: {wp_id}'), deleted

        if action == 'rename_waypoint':
            if self._store is None:
                return False, 'waypoint store unavailable', False
            wp_id = str(payload.get('id') or payload.get('waypoint_id') or '').strip()
            new_name = str(payload.get('name') or payload.get('new_name') or '')
            try:
                updated = self._store.rename_waypoint(wp_id, new_name)
            except (ValueError, OSError) as exc:
                return False, f'rename_waypoint failed: {exc}', False
            if updated is None:
                return False, f'waypoint not found: {wp_id}', False
            return True, f"renamed waypoint to {updated['name']}", True

        return False, f'unknown nav command action: {action!r}', False

    # ------- Planning & Control Loop -------

    def _current_goal(self) -> NavGoal | None:
        if 0 <= self._current_idx < len(self._waypoints):
            return self._waypoints[self._current_idx]
        return None

    def _build_planning_costmap(self, robot_pose: Pose2D, now_s: float) -> Costmap2D:
        assert self._static_costmap is not None
        scan = self._fresh_scan(now_s)
        if scan is None:
            return self._static_costmap
        return self._static_costmap.with_dynamic_scan(
            scan,
            robot_pose,
            lidar_offset_x_m=self._lidar_offset_x_m,
            lidar_offset_y_m=self._lidar_offset_y_m,
            lidar_offset_yaw_rad=self._lidar_offset_yaw_rad,
        )

    def _plan_current_goal(
        self,
        *,
        now_s: float,
        is_replan: bool,
        was_driving: bool,
    ) -> bool:
        self._flush_pending_map()
        goal = self._current_goal()
        if goal is None:
            self._fail('无有效导航目标', trigger_stop=was_driving)
            return False
        if self._static_costmap is None:
            self._fail('地图未就绪', trigger_stop=was_driving)
            return False
        robot_pose = self.get_robot_pose(now_s=now_s)
        if robot_pose is None:
            self._fail('定位 TF 未就绪', trigger_stop=was_driving)
            return False

        self._state = 'replanning' if is_replan else 'planning'
        self._status_dirty = True

        costmap = self._build_planning_costmap(robot_pose, now_s)
        path = plan_path(
            costmap,
            robot_pose,
            goal.pose,
            snap_radius_m=self._snap_radius_m,
        )
        if path is None:
            if is_replan and self._replan_count < self._max_replan_attempts:
                # Hold stopped in 'replanning' and allow subsequent retry attempts after cooldown.
                self._follower.reset_velocity()
                self._stop_burst_remaining = STOP_BURST_PACKETS if was_driving else 0
                self._message = f'障碍物阻塞，等待重规划 ({self._replan_count}/{self._max_replan_attempts})'
                self._last_replan_t = now_s
                self._status_dirty = True
                return False
            msg = (
                f'路径被障碍阻塞，重规划失败 ({self._replan_count}/{self._max_replan_attempts})'
                if is_replan
                else '无法规划可行路径 (目标点被障碍遮挡或不可达)'
            )
            self._fail(msg, trigger_stop=was_driving)
            return False

        self._active_path = path
        self._follower.set_path(path)
        self._state = 'navigating'
        label = goal.name or f'({goal.pose.x:.2f}, {goal.pose.y:.2f})'
        self._message = f'绕障重规划成功，继续前往 {label}' if is_replan else f'正在前往 {label}'
        self._last_replan_t = now_s
        self._last_block_check_t = now_s
        self._stop_burst_remaining = 0
        self._plan_dirty = True
        self._status_dirty = True
        return True

    def _fail(self, message: str, *, trigger_stop: bool) -> None:
        self._follower.reset()
        self._active_path = []
        self._plan_dirty = True
        self._state = 'failed'
        self._message = message
        self._distance_remaining_m = None
        self._eta_s = None
        self._stop_burst_remaining = STOP_BURST_PACKETS if trigger_stop else 0
        self._status_dirty = True

    def step(self, now_s: float | None = None) -> StepResult:
        """Advance control loop by one tick (called at 20 Hz)."""
        now = self._mono_clock() if now_s is None else now_s
        dt = 0.05 if self._last_step_t is None else max(0.01, min(0.25, now - self._last_step_t))
        self._last_step_t = now

        cmd_vel: tuple[float, float, float] | None = None

        if self._state == 'replanning':
            if (now - self._last_replan_t) >= self._replan_cooldown_s:
                if self._replan_count >= self._max_replan_attempts:
                    self._fail(
                        f'路径持续被障碍阻塞，已达最大重规划次数 ({self._max_replan_attempts})',
                        trigger_stop=False,
                    )
                else:
                    self._replan_count += 1
                    self._plan_current_goal(now_s=now, is_replan=True, was_driving=False)
            if self._stop_burst_remaining > 0:
                self._stop_burst_remaining -= 1
                cmd_vel = (0.0, 0.0, 0.0)

        elif self._state == 'navigating':
            robot_pose = self.get_robot_pose(now_s=now)
            if robot_pose is None:
                self._fail('定位丢失 (TF 超时)', trigger_stop=True)
            elif self._static_costmap is None:
                self._fail('地图丢失', trigger_stop=True)
            else:
                # Periodic dynamic obstacle check along remaining path.
                blocked = False
                if (now - self._last_block_check_t) >= self._replan_check_interval_s:
                    self._last_block_check_t = now
                    scan = self._fresh_scan(now)
                    if scan is not None and self._active_path:
                        dyn_cm = self._build_planning_costmap(robot_pose, now)
                        blocked = is_path_blocked(
                            dyn_cm,
                            self._active_path,
                            robot_pose,
                            lookahead_m=self._block_lookahead_m,
                        )

                if blocked and (now - self._last_replan_t) >= self._replan_cooldown_s:
                    if self._replan_count >= self._max_replan_attempts:
                        self._fail(
                            f'路径被动态障碍阻塞，已达最大重规划次数 ({self._max_replan_attempts})',
                            trigger_stop=True,
                        )
                    else:
                        self._replan_count += 1
                        self._plan_current_goal(now_s=now, is_replan=True, was_driving=True)

            # Re-check state after potential replan / failure.
            if self._state == 'navigating':
                robot_pose = self.get_robot_pose(now_s=now)
                assert robot_pose is not None
                out = self._follower.compute(robot_pose, dt)
                self._distance_remaining_m = out.distance_remaining_m
                self._eta_s = out.eta_s

                if out.arrived:
                    self._handle_waypoint_arrived(now_s=now)
                    if self._stop_burst_remaining > 0:
                        self._stop_burst_remaining -= 1
                        cmd_vel = (0.0, 0.0, 0.0)
                else:
                    cmd_vel = (out.vx, out.vy, out.wz)
            elif self._stop_burst_remaining > 0:
                self._stop_burst_remaining -= 1
                cmd_vel = (0.0, 0.0, 0.0)

        else:
            # Idle, paused, succeeded, failed, canceled: only drain pending stop-burst, then silent!
            if self._stop_burst_remaining > 0:
                self._stop_burst_remaining -= 1
                cmd_vel = (0.0, 0.0, 0.0)

        status_changed = self._status_dirty
        plan_changed = self._plan_dirty
        self._status_dirty = False
        self._plan_dirty = False
        return StepResult(
            cmd_vel=cmd_vel,
            status_changed=status_changed,
            plan_changed=plan_changed,
        )

    def _handle_waypoint_arrived(self, now_s: float) -> None:
        goal = self._current_goal()
        if self._current_idx + 1 < len(self._waypoints):
            self._current_idx += 1
            self._replan_count = 0
            self._plan_current_goal(now_s=now_s, is_replan=False, was_driving=True)
            return

        if self._loop and len(self._waypoints) > 0:
            self._current_idx = 0
            self._replan_count = 0
            self._plan_current_goal(now_s=now_s, is_replan=False, was_driving=True)
            return

        label = goal.name if (goal and goal.name) else '目标点'
        self._follower.reset()
        self._active_path = []
        self._plan_dirty = True
        self._state = 'succeeded'
        self._distance_remaining_m = 0.0
        self._eta_s = 0.0
        self._message = f'已到达 {label}'
        self._stop_burst_remaining = STOP_BURST_PACKETS
        self._status_dirty = True

    def status_dict(self, now_s: float | None = None) -> dict[str, Any]:
        """Build JSON-serializable telemetry dict matching ``NavStatusTelemetry``."""
        goal = self._current_goal()
        goal_pose_dict = (
            {
                'x': round(goal.pose.x, 4),
                'y': round(goal.pose.y, 4),
                'yaw': round(goal.pose.yaw, 4),
            }
            if goal is not None
            else None
        )
        return {
            'state': self._state,
            'goal_name': goal.name if goal is not None else None,
            'goal_pose': goal_pose_dict,
            'distance_remaining_m': (
                None
                if self._distance_remaining_m is None
                else round(float(self._distance_remaining_m), 3)
            ),
            'eta_s': None if self._eta_s is None else round(float(self._eta_s), 1),
            'current_waypoint_index': int(self._current_idx),
            'total_waypoints': len(self._waypoints),
            'loop': bool(self._loop),
            'replan_count': int(self._replan_count),
            'map_ready': self.map_ready,
            'map_topic': self._map_topic,
            'tf_ready': self.tf_ready(now_s=now_s),
            'message': self._message,
            'timestamp_s': round(float(self._wall_clock()), 2),
        }

    def status_json(self, now_s: float | None = None) -> str:
        return json.dumps(self.status_dict(now_s=now_s), ensure_ascii=False, separators=(',', ':'))


class MentorPiNavNode(_RosNode):
    """ROS 2 wrapper node exposing MentorPi's lightweight 2D navigation stack."""

    def __init__(self) -> None:
        if rclpy is None:
            raise RuntimeError('rclpy is not installed; cannot instantiate MentorPiNavNode')
        super().__init__('mentorpi_nav')

        self.declare_parameter('control_rate_hz', DEFAULT_CONTROL_RATE_HZ)
        self.declare_parameter('waypoints_file', str(DEFAULT_WAYPOINTS_PATH))
        self.declare_parameter('robot_radius_m', DEFAULT_ROBOT_RADIUS_M)
        self.declare_parameter('inflation_radius_m', DEFAULT_INFLATION_RADIUS_M)
        self.declare_parameter('occupied_threshold', DEFAULT_OCCUPIED_THRESHOLD)
        self.declare_parameter('snap_radius_m', DEFAULT_SNAP_RADIUS_M)
        self.declare_parameter('allow_unknown', False)
        self.declare_parameter('max_linear_vel', DEFAULT_MAX_LINEAR_VEL)
        self.declare_parameter('max_angular_vel', DEFAULT_MAX_ANGULAR_VEL)
        self.declare_parameter('accel_limit_linear', DEFAULT_ACCEL_LIMIT_LINEAR)
        self.declare_parameter('accel_limit_angular', DEFAULT_ACCEL_LIMIT_ANGULAR)
        self.declare_parameter('lookahead_dist', DEFAULT_LOOKAHEAD_DIST)
        self.declare_parameter('xy_goal_tolerance', DEFAULT_XY_GOAL_TOLERANCE)
        self.declare_parameter('yaw_goal_tolerance', DEFAULT_YAW_GOAL_TOLERANCE)
        self.declare_parameter('max_replan_attempts', DEFAULT_MAX_REPLAN_ATTEMPTS)
        self.declare_parameter('min_map_rebuild_interval_s', DEFAULT_MIN_MAP_REBUILD_INTERVAL_S)
        self.declare_parameter('lidar_offset_x_m', DEFAULT_LIDAR_OFFSET_X_M)
        default_lx, default_ly, default_rx, default_ry = detect_joystick_stick_axes()
        self.declare_parameter('joy_deadzone', DEFAULT_JOY_DEADZONE)
        self.declare_parameter('joy_axis_lx', default_lx)
        self.declare_parameter('joy_axis_ly', default_ly)
        self.declare_parameter('joy_axis_rx', default_rx)
        self.declare_parameter('joy_axis_ry', default_ry)

        p = self.get_parameter
        rate_hz = max(5.0, float(p('control_rate_hz').value))
        waypoints_file = Path(str(p('waypoints_file').value)).expanduser()
        self._joy_deadzone = float(p('joy_deadzone').value)
        self._joy_axes = (
            int(p('joy_axis_lx').value),
            int(p('joy_axis_ly').value),
            int(p('joy_axis_rx').value),
            int(p('joy_axis_ry').value),
        )

        self._store = WaypointStore(waypoints_file)
        if self._store.load_error:
            self.get_logger().warn(
                f'could not parse waypoints file {waypoints_file}: {self._store.load_error}'
            )

        self._engine = NavigationEngine(
            waypoint_store=self._store,
            robot_radius_m=float(p('robot_radius_m').value),
            inflation_radius_m=float(p('inflation_radius_m').value),
            occupied_threshold=int(p('occupied_threshold').value),
            snap_radius_m=float(p('snap_radius_m').value),
            allow_unknown=bool(p('allow_unknown').value),
            max_linear_vel=float(p('max_linear_vel').value),
            max_angular_vel=float(p('max_angular_vel').value),
            accel_limit_linear=float(p('accel_limit_linear').value),
            accel_limit_angular=float(p('accel_limit_angular').value),
            lookahead_dist=float(p('lookahead_dist').value),
            xy_goal_tolerance=float(p('xy_goal_tolerance').value),
            yaw_goal_tolerance=float(p('yaw_goal_tolerance').value),
            max_replan_attempts=int(p('max_replan_attempts').value),
            min_map_rebuild_interval_s=float(p('min_map_rebuild_interval_s').value),
            lidar_offset_x_m=float(p('lidar_offset_x_m').value),
        )

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        tf_static_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publishers
        self._cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._plan_pub = self.create_publisher(NavPath, '/nav/plan', latched_qos)
        self._status_pub = self.create_publisher(String, '/nav/status', latched_qos)
        self._waypoints_pub = self.create_publisher(String, '/nav/waypoints', latched_qos)

        # Dual map subscriptions (start transient_local/reliable; auto-adapt if a publisher is volatile).
        self._map_subs: dict[str, Any] = {}
        self._map_durabilities: dict[str, Any] = {}
        self._map_seen: dict[str, bool] = {'/map': False, '/rtabmap/grid_map': False}
        for map_topic in ('/map', '/rtabmap/grid_map'):
            self._create_map_sub(map_topic, DurabilityPolicy.TRANSIENT_LOCAL)

        # Sensor, TF, and command subscriptions
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        self.create_subscription(TFMessage, '/tf', self._tf_cb, 20)
        self.create_subscription(TFMessage, '/tf_static', self._tf_static_cb, tf_static_qos)
        self.create_subscription(Joy, '/joy', self._joy_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self._goal_pose_cb, 10)
        self.create_subscription(String, '/nav/command', self._nav_command_cb, 10)
        self.create_subscription(String, '/mode/status', self._mode_status_cb, latched_qos)

        # Services
        self.create_service(Trigger, '/nav/cancel', self._cancel_srv_cb)
        self.create_service(SetBool, '/nav/pause', self._pause_srv_cb)

        # Timers
        self._last_status_pub_t = 0.0
        self._control_timer = self.create_timer(1.0 / rate_hz, self._control_tick)
        self._qos_guard_timer = self.create_timer(2.0, self._check_map_qos)

        self._publish_waypoints()
        self._publish_status()
        self.get_logger().info(
            f'mentorpi_nav ready (rate={rate_hz:.0f}Hz, waypoints={len(self._store.list_waypoints())})'
        )

    def _create_map_sub(self, topic: str, durability: Any) -> None:
        old_sub = self._map_subs.get(topic)
        if old_sub is not None:
            self.destroy_subscription(old_sub)
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=durability,
        )
        self._map_subs[topic] = self.create_subscription(
            OccupancyGrid,
            topic,
            lambda msg, t=topic: self._map_cb(msg, t),
            qos,
        )
        self._map_durabilities[topic] = durability

    def _check_map_qos(self) -> None:
        """Adapt map subscription durability if a publisher only offers VOLATILE."""
        for topic in ('/map', '/rtabmap/grid_map'):
            if self._map_seen.get(topic):
                continue
            try:
                infos = self.get_publishers_info_by_topic(topic)
            except Exception:
                continue
            if not infos:
                continue
            has_transient = any(
                info.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                for info in infos
            )
            desired = (
                DurabilityPolicy.TRANSIENT_LOCAL if has_transient else DurabilityPolicy.VOLATILE
            )
            if desired != self._map_durabilities.get(topic):
                self.get_logger().info(
                    f'adapting {topic} subscription durability to {desired.name}'
                )
                self._create_map_sub(topic, desired)

    # ------- Subscription Callbacks -------

    def _map_cb(self, msg: Any, topic: str) -> None:
        try:
            self._map_seen[topic] = True
            info = msg.info
            origin = info.origin
            grid = OccupancyGrid2D(
                width=int(info.width),
                height=int(info.height),
                resolution=float(info.resolution),
                origin_x=float(origin.position.x),
                origin_y=float(origin.position.y),
                origin_yaw=yaw_from_quaternion(
                    float(origin.orientation.x),
                    float(origin.orientation.y),
                    float(origin.orientation.z),
                    float(origin.orientation.w),
                ),
                data=msg.data,
                frame_id=str(msg.header.frame_id or 'map'),
            )
            self._engine.update_map(grid, topic=topic)
        except Exception as exc:
            self.get_logger().error(f'map update error ({topic}): {exc}')

    def _scan_cb(self, msg: Any) -> None:
        self._engine.update_scan(
            LaserScan2D(
                angle_min=float(msg.angle_min),
                angle_increment=float(msg.angle_increment),
                range_min=float(msg.range_min),
                range_max=float(msg.range_max),
                ranges=msg.ranges,
                stamp=time.monotonic(),
            )
        )

    def _odom_cb(self, msg: Any) -> None:
        pose = msg.pose.pose
        self._engine.update_odom_pose(
            Pose2D(
                x=float(pose.position.x),
                y=float(pose.position.y),
                yaw=yaw_from_quaternion(
                    float(pose.orientation.x),
                    float(pose.orientation.y),
                    float(pose.orientation.z),
                    float(pose.orientation.w),
                ),
            )
        )

    def _tf_cb(self, msg: Any) -> None:
        for tr in msg.transforms:
            parent = _strip_frame(str(tr.header.frame_id))
            child = _strip_frame(str(tr.child_frame_id))
            t = tr.transform.translation
            r = tr.transform.rotation
            pose = Pose2D(
                x=float(t.x),
                y=float(t.y),
                yaw=yaw_from_quaternion(float(r.x), float(r.y), float(r.z), float(r.w)),
            )
            if parent == 'map' and child == 'odom':
                self._engine.update_map_to_odom(pose)
            elif parent == 'odom' and child == 'base_link':
                self._engine.update_odom_pose(pose)
            elif parent == 'map' and child == 'base_link':
                self._engine.update_direct_map_to_base(pose)

    def _tf_static_cb(self, msg: Any) -> None:
        for tr in msg.transforms:
            parent = _strip_frame(str(tr.header.frame_id))
            child = _strip_frame(str(tr.child_frame_id))
            if parent == 'base_link' and child == 'laser_frame':
                t = tr.transform.translation
                r = tr.transform.rotation
                self._engine.set_lidar_extrinsic(
                    float(t.x),
                    float(t.y),
                    yaw_from_quaternion(float(r.x), float(r.y), float(r.z), float(r.w)),
                )

    def _joy_cb(self, msg: Any) -> None:
        if (
            is_joy_stick_active(msg.axes, self._joy_axes, self._joy_deadzone)
            and self._engine.handle_manual_override()
        ):
            self.get_logger().info('manual joystick input detected; navigation canceled')
            self._publish_plan()
            self._publish_status()

    def _goal_pose_cb(self, msg: Any) -> None:
        pose = msg.pose
        goal = Pose2D(
            x=float(pose.position.x),
            y=float(pose.position.y),
            yaw=yaw_from_quaternion(
                float(pose.orientation.x),
                float(pose.orientation.y),
                float(pose.orientation.z),
                float(pose.orientation.w),
            ),
        )
        ok = self._engine.start_goal(goal)
        self.get_logger().info(
            f'received /goal_pose ({goal.x:.2f}, {goal.y:.2f}, {math.degrees(goal.yaw):.0f}deg) -> ok={ok}'
        )
        self._publish_plan()
        self._publish_status()

    def _nav_command_cb(self, msg: Any) -> None:
        ok, info_msg, wps_changed = self._engine.handle_command_json(str(msg.data))
        if not ok:
            self.get_logger().warn(f'/nav/command rejected: {info_msg}')
        else:
            self.get_logger().info(f'/nav/command: {info_msg}')
        if wps_changed:
            self._publish_waypoints()
        self._publish_plan()
        self._publish_status()

    def _mode_status_cb(self, msg: Any) -> None:
        raw_mode = str(msg.data) if msg.data is not None else ''
        normalized = raw_mode.strip().lower() or 'unknown'
        if normalized != self._engine.robot_mode:
            self._map_seen = {'/map': False, '/rtabmap/grid_map': False}
        changed = self._engine.handle_mode_change(normalized)
        if changed:
            if normalized in _MAP_MODES and not self._engine.map_ready:
                for map_topic in ('/map', '/rtabmap/grid_map'):
                    self._create_map_sub(map_topic, DurabilityPolicy.TRANSIENT_LOCAL)
            elif normalized in ('idle', 'follow'):
                for map_topic in ('/map', '/rtabmap/grid_map'):
                    if self._map_durabilities.get(map_topic) != DurabilityPolicy.TRANSIENT_LOCAL:
                        self._create_map_sub(map_topic, DurabilityPolicy.TRANSIENT_LOCAL)
            self.get_logger().info(
                f'mode status -> {normalized}; cleared stale map/TF and synced nav state'
            )
            self._publish_plan()
            self._publish_status()

    # ------- Services -------

    def _cancel_srv_cb(self, _req: Any, res: Any) -> Any:
        ok, msg = self._engine.cancel('导航已取消', send_stop_burst=True)
        res.success = ok
        res.message = msg
        self._publish_plan()
        self._publish_status()
        return res

    def _pause_srv_cb(self, req: Any, res: Any) -> Any:
        ok, msg = self._engine.set_paused(bool(req.data))
        res.success = ok
        res.message = msg
        self._publish_plan()
        self._publish_status()
        return res

    # ------- Control Loop & Publishers -------

    def _control_tick(self) -> None:
        try:
            now = time.monotonic()
            result = self._engine.step(now_s=now)
            if result.cmd_vel is not None:
                twist = Twist()
                twist.linear.x = float(result.cmd_vel[0])
                twist.linear.y = float(result.cmd_vel[1])
                twist.angular.z = float(result.cmd_vel[2])
                self._cmd_vel_pub.publish(twist)

            if result.plan_changed:
                self._publish_plan()

            status_interval = 0.5 if self._engine.is_active() else 1.0
            if result.status_changed or (now - self._last_status_pub_t) >= status_interval:
                self._publish_status()
                self._last_status_pub_t = now
        except Exception as exc:  # pragma: no cover - never crash spin loop
            self.get_logger().error(f'nav control tick error: {exc}')

    def _publish_status(self) -> None:
        msg = String()
        msg.data = self._engine.status_json()
        self._status_pub.publish(msg)

    def _publish_waypoints(self) -> None:
        msg = String()
        msg.data = self._store.to_json()
        self._waypoints_pub.publish(msg)

    def _publish_plan(self) -> None:
        path_msg = NavPath()
        stamp = self.get_clock().now().to_msg()
        path_msg.header.stamp = stamp
        path_msg.header.frame_id = 'map'
        poses = []
        for wp in self._engine.active_path:
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = 'map'
            ps.pose.position.x = float(wp.x)
            ps.pose.position.y = float(wp.y)
            ps.pose.position.z = 0.0
            qx, qy, qz, qw = quaternion_from_yaw(wp.yaw)
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            poses.append(ps)
        path_msg.poses = poses
        self._plan_pub.publish(path_msg)

    def shutdown(self) -> None:
        if self._engine.is_active():
            self._engine.cancel('节点关闭，导航停止', send_stop_burst=False)
            twist = Twist()
            self._cmd_vel_pub.publish(twist)


def main(args: list[str] | None = None) -> None:
    if rclpy is None:
        raise RuntimeError('rclpy is not installed; cannot run mentorpi_nav')
    rclpy.init(args=args)
    node = MentorPiNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
