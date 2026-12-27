"""Unit & closed-loop simulation tests for mentorpi_nav (pure Python, no ROS required)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

# Allow running directly via `python3 -m unittest` without colcon install.
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from mentorpi_nav.follower import (  # noqa: E402
    DEFAULT_XY_GOAL_TOLERANCE,
    DEFAULT_YAW_GOAL_TOLERANCE,
)
from mentorpi_nav.nav_node import (  # noqa: E402
    STOP_BURST_PACKETS,
    NavGoal,
    NavigationEngine,
    compose_pose2d,
    detect_joystick_stick_axes,
    is_joy_stick_active,
)
from mentorpi_nav.planner import (  # noqa: E402
    INSCRIBED_COST,
    LETHAL_COST,
    MAX_SOFT_COST,
    Costmap2D,
    LaserScan2D,
    OccupancyGrid2D,
    Pose2D,
    is_path_blocked,
    normalize_angle,
    plan_path,
)
from mentorpi_nav.waypoint_store import WaypointStore  # noqa: E402


EXPECTED_NAV_STATUS_KEYS = {
    'state',
    'goal_name',
    'goal_pose',
    'distance_remaining_m',
    'eta_s',
    'current_waypoint_index',
    'total_waypoints',
    'loop',
    'replan_count',
    'map_ready',
    'map_topic',
    'tf_ready',
    'message',
    'timestamp_s',
}


def _make_l_shaped_room_grid(
    width: int = 80,
    height: int = 80,
    resolution: float = 0.05,
) -> tuple[OccupancyGrid2D, list[tuple[float, float]]]:
    """Build a 4m x 4m room with outer walls + an interior L-shaped barrier wall.

    Barrier runs horizontally at y=2.0m from x=0.0m to x=2.6m (leaving a 1.4m
    doorway on the right side x=2.6..4.0m), forcing a detour around the wall.
    """
    data = [0] * (width * height)
    wall_centers: list[tuple[float, float]] = []

    def mark_wall(gx: int, gy: int) -> None:
        if 0 <= gx < width and 0 <= gy < height:
            data[gy * width + gx] = 100

    # Outer boundary walls
    for gx in range(width):
        mark_wall(gx, 0)
        mark_wall(gx, height - 1)
    for gy in range(height):
        mark_wall(0, gy)
        mark_wall(width - 1, gy)

    # Interior horizontal wall at gy=40 (y=2.0m), gx=0..52 (x=0..2.6m)
    for gx in range(0, 53):
        mark_wall(gx, 40)
        mark_wall(gx, 41)
    # Interior vertical stub forming an L-corner at gx=52, gy=24..41 (y=1.2..2.05m)
    for gy in range(24, 42):
        mark_wall(52, gy)

    for gy in range(height):
        for gx in range(width):
            if data[gy * width + gx] >= 65:
                wall_centers.append(((gx + 0.5) * resolution, (gy + 0.5) * resolution))

    grid = OccupancyGrid2D(
        width=width,
        height=height,
        resolution=resolution,
        origin_x=0.0,
        origin_y=0.0,
        data=data,
    )
    return grid, wall_centers


def _make_open_room_grid(
    width: int = 80,
    height: int = 80,
    resolution: float = 0.05,
) -> OccupancyGrid2D:
    data = [0] * (width * height)
    for gx in range(width):
        data[gx] = 100
        data[(height - 1) * width + gx] = 100
    for gy in range(height):
        data[gy * width] = 100
        data[gy * width + (width - 1)] = 100
    return OccupancyGrid2D(
        width=width,
        height=height,
        resolution=resolution,
        origin_x=0.0,
        origin_y=0.0,
        data=data,
    )


def _simulate_lidar_obstacle_scan(
    robot_pose: Pose2D,
    obstacle_rects: list[tuple[float, float, float, float]],
    *,
    num_beams: int = 360,
    lidar_offset_x_m: float = -0.012242,
    range_max: float = 6.0,
) -> LaserScan2D:
    """Ray-march synthetic 360-deg LaserScan hits against axis-aligned obstacle boxes."""
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / num_beams
    cos_r = math.cos(robot_pose.yaw)
    sin_r = math.sin(robot_pose.yaw)
    lx = robot_pose.x + cos_r * lidar_offset_x_m
    ly = robot_pose.y + sin_r * lidar_offset_x_m

    ranges: list[float] = []
    for i in range(num_beams):
        world_ang = robot_pose.yaw + angle_min + i * angle_inc
        dx = math.cos(world_ang)
        dy = math.sin(world_ang)
        best_r = float('inf')
        for x0, y0, x1, y1 in obstacle_rects:
            # Slab intersection
            t_min, t_max = 0.0, range_max
            if abs(dx) < 1e-9:
                if lx < x0 or lx > x1:
                    continue
            else:
                tx1 = (x0 - lx) / dx
                tx2 = (x1 - lx) / dx
                t_min = max(t_min, min(tx1, tx2))
                t_max = min(t_max, max(tx1, tx2))
            if abs(dy) < 1e-9:
                if ly < y0 or ly > y1:
                    continue
            else:
                ty1 = (y0 - ly) / dy
                ty2 = (y1 - ly) / dy
                t_min = max(t_min, min(ty1, ty2))
                t_max = min(t_max, max(ty1, ty2))
            if t_max >= t_min and t_min >= 0.05:
                best_r = min(best_r, t_min)
        ranges.append(best_r if math.isfinite(best_r) else float('inf'))

    return LaserScan2D(
        angle_min=angle_min,
        angle_increment=angle_inc,
        range_min=0.05,
        range_max=range_max,
        ranges=ranges,
    )


def _inverse_compose_odom(map_to_odom: Pose2D, map_pose: Pose2D) -> Pose2D:
    """Compute ``odom_pose`` such that ``compose_pose2d(map_to_odom, odom_pose) == map_pose``."""
    dx = map_pose.x - map_to_odom.x
    dy = map_pose.y - map_to_odom.y
    c = math.cos(-map_to_odom.yaw)
    s = math.sin(-map_to_odom.yaw)
    return Pose2D(
        x=c * dx - s * dy,
        y=s * dx + c * dy,
        yaw=normalize_angle(map_pose.yaw - map_to_odom.yaw),
    )


class TestCostmapAndPlanner(unittest.TestCase):
    def test_inflation_clearance_and_soft_decay(self):
        # Single obstacle cell at center (20, 20) in a 41x41 grid @ 0.05m
        data = [0] * (41 * 41)
        data[20 * 41 + 20] = 100
        grid = OccupancyGrid2D(41, 41, 0.05, 0.0, 0.0, data)
        cm = Costmap2D(grid, robot_radius_m=0.17, inflation_radius_m=0.28)

        self.assertEqual(cm.get_cost(20, 20), LETHAL_COST)
        # 3 cells = 0.15m <= 0.17m -> inscribed lethal
        self.assertEqual(cm.get_cost(23, 20), INSCRIBED_COST)
        self.assertFalse(cm.is_traversable(23, 20))
        # 4 cells = 0.20m (0.17 < 0.20 < 0.28) -> positive soft decay cost, traversable
        c_mid = cm.get_cost(24, 20)
        c_edge = cm.get_cost(25, 20)  # 0.25m
        self.assertTrue(0 < c_edge < c_mid <= MAX_SOFT_COST)
        self.assertTrue(cm.is_traversable(24, 20))
        # 7 cells = 0.35m > 0.28m -> free
        self.assertEqual(cm.get_cost(27, 20), 0)

        # Verify NumPy and pure-Python costmap builders produce identical costs.
        with mock.patch('mentorpi_nav.planner.np', None):
            cm_py = Costmap2D(grid, robot_radius_m=0.17, inflation_radius_m=0.28)
        for gy in range(41):
            for gx in range(41):
                self.assertEqual(cm.get_cost(gx, gy), cm_py.get_cost(gx, gy))

    def test_nearest_free_snapping_and_unreachable_wall_rejection(self):
        grid = _make_open_room_grid(60, 60, 0.05)
        cm = Costmap2D(grid, robot_radius_m=0.17, inflation_radius_m=0.28)

        start = Pose2D(1.5, 1.5, 0.0)
        # Goal sits barely inside the left wall inflation (x=0.15m, wall at x=0.0..0.05m):
        # nearest free cell is at x~0.25m (0.10m away, well within 0.25m snap radius).
        barely_inflated_goal = Pose2D(0.16, 1.5, 0.0)
        path = plan_path(cm, start, barely_inflated_goal, snap_radius_m=0.25)
        self.assertIsNotNone(path)
        self.assertGreaterEqual(len(path), 2)

        # Deep inside a solid wall block (no free cell within 0.25m) -> None.
        wall_data = list(grid.data)
        for gy in range(20, 40):
            for gx in range(20, 40):
                wall_data[gy * 60 + gx] = 100
        blocked_cm = Costmap2D(OccupancyGrid2D(60, 60, 0.05, 0.0, 0.0, wall_data))
        deep_goal = Pose2D(1.5, 1.5, 0.0)
        self.assertIsNone(plan_path(blocked_cm, Pose2D(0.6, 0.6, 0.0), deep_goal, snap_radius_m=0.25))

    def test_is_path_blocked_projects_forward_and_avoids_near_inflation_self_block(self):
        # Open 4m x 4m room with a wall obstacle at gx=20, gy=20 (x=1.025, y=1.025).
        # At y=1.175 (0.15m from obstacle center <= robot_radius 0.17m) cell is INSCRIBED_COST (not LETHAL).
        data = [0] * (80 * 80)
        data[20 * 80 + 20] = 100
        cm = Costmap2D(OccupancyGrid2D(80, 80, 0.05, 0.0, 0.0, data), robot_radius_m=0.17, inflation_radius_m=0.28)

        # 1) Obstacle strictly BEHIND robot along polyline must NOT trigger blocked.
        path_away = [
            Pose2D(0.80, 1.175, 0.0),
            Pose2D(1.025, 1.175, 0.0),  # inscribed cell behind robot
            Pose2D(1.30, 1.175, 0.0),
            Pose2D(2.00, 1.175, 0.0),
        ]
        robot_past_obstacle = Pose2D(1.22, 1.175, 0.0)
        self.assertFalse(is_path_blocked(cm, path_away, robot_past_obstacle))

        # 2) Non-lethal inflation cell right in front of robot (< min_clearance_m=0.20m)
        # while escaping inflation into free space must NOT self-block.
        robot_in_inflation = Pose2D(1.025, 1.175, math.pi / 2.0)
        escape_path = [
            Pose2D(1.025, 1.175, math.pi / 2.0),
            Pose2D(1.025, 1.275, math.pi / 2.0),  # 0.10m away, still mild/free edge
            Pose2D(1.025, 2.20, math.pi / 2.0),
        ]
        self.assertFalse(is_path_blocked(cm, escape_path, robot_in_inflation))

        # 3) Non-traversable cell >= min_clearance_m (0.20m) ahead MUST trigger blocked.
        approaching_robot = Pose2D(0.70, 1.175, 0.0)
        approach_path = [Pose2D(0.70, 1.175, 0.0), Pose2D(1.60, 1.175, 0.0)]
        self.assertTrue(is_path_blocked(cm, approach_path, approaching_robot))

        # 4) Actual LETHAL cell at >= robot_radius_m (0.17m) ahead (even < 0.20m) MUST trigger blocked.
        robot_near_lethal = Pose2D(0.84, 1.025, 0.0)  # 0.185m from lethal center (1.025, 1.025)
        lethal_path = [Pose2D(0.84, 1.025, 0.0), Pose2D(1.50, 1.025, 0.0)]
        self.assertTrue(is_path_blocked(cm, lethal_path, robot_near_lethal))

        # 5) Single-point path: ignores nearby non-lethal inflation (< 0.20m), blocks lethal or >= 0.20m.
        self.assertFalse(is_path_blocked(cm, [Pose2D(1.025, 1.175, 0.0)], Pose2D(1.025, 1.25, 0.0)))
        self.assertTrue(is_path_blocked(cm, [Pose2D(1.025, 1.175, 0.0)], Pose2D(1.025, 1.50, 0.0)))
        self.assertTrue(is_path_blocked(cm, [Pose2D(1.025, 1.025, 0.0)], Pose2D(1.025, 1.10, 0.0)))


class TestClosedLoopNavigation(unittest.TestCase):
    def test_closed_loop_l_shaped_room_navigation_clearance_and_stop_burst(self):
        grid, wall_centers = _make_l_shaped_room_grid()
        clock = {'mono': 10.0, 'wall': 1735300000.0}

        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/rtabmap/grid_map', now_s=clock['mono'])

        # Use a non-trivial map->odom transform to exercise SE(2) TF composition!
        map_to_odom = Pose2D(0.45, -0.30, 0.40)
        robot_map = Pose2D(0.80, 0.80, 0.0)
        goal_pose = Pose2D(0.90, 3.10, -math.pi / 2.0)

        engine.update_map_to_odom(map_to_odom, now_s=clock['mono'])
        engine.update_odom_pose(_inverse_compose_odom(map_to_odom, robot_map), now_s=clock['mono'])

        # Idle before goal: must be completely silent on /cmd_vel!
        idle_step = engine.step(now_s=clock['mono'])
        self.assertIsNone(idle_step.cmd_vel)

        ok = engine.start_goal(goal_pose, name='客厅', now_s=clock['mono'])
        self.assertTrue(ok)
        self.assertEqual(engine.state, 'navigating')
        self.assertGreater(len(engine.active_path), 2)

        # Verify NavStatusTelemetry schema matches app/src/types/ros.ts verbatim.
        status = json.loads(engine.status_json(now_s=clock['mono']))
        self.assertEqual(set(status.keys()), EXPECTED_NAV_STATUS_KEYS)
        self.assertTrue(status['map_ready'])
        self.assertEqual(status['map_topic'], '/rtabmap/grid_map')
        self.assertTrue(status['tf_ready'])
        self.assertEqual(status['goal_name'], '客厅')

        # Run 20 Hz closed-loop holonomic simulation.
        dt = 0.05
        min_wall_clearance = float('inf')
        max_steps = 900  # 45s sim budget
        for _ in range(max_steps):
            clock['mono'] += dt
            clock['wall'] += dt
            engine.update_map_to_odom(map_to_odom, now_s=clock['mono'])
            engine.update_odom_pose(_inverse_compose_odom(map_to_odom, robot_map), now_s=clock['mono'])

            res = engine.step(now_s=clock['mono'])
            if engine.state == 'succeeded':
                # First stop-burst zero already emitted on arrival tick.
                self.assertEqual(res.cmd_vel, (0.0, 0.0, 0.0))
                break

            self.assertEqual(engine.state, 'navigating')
            self.assertIsNotNone(res.cmd_vel)
            vx, vy, wz = res.cmd_vel
            # Holonomic body-frame -> map-frame integration.
            c = math.cos(robot_map.yaw)
            s = math.sin(robot_map.yaw)
            robot_map = Pose2D(
                x=robot_map.x + (c * vx - s * vy) * dt,
                y=robot_map.y + (s * vx + c * vy) * dt,
                yaw=normalize_angle(robot_map.yaw + wz * dt),
            )
            # Track worst-case clearance from every static wall cell center.
            d_wall = min(math.hypot(robot_map.x - wx, robot_map.y - wy) for wx, wy in wall_centers)
            min_wall_clearance = min(min_wall_clearance, d_wall)

        self.assertEqual(engine.state, 'succeeded')
        # Exact arrival within xy & yaw tolerances.
        pos_err = math.hypot(robot_map.x - goal_pose.x, robot_map.y - goal_pose.y)
        yaw_err = abs(normalize_angle(robot_map.yaw - goal_pose.yaw))
        self.assertLessEqual(pos_err, DEFAULT_XY_GOAL_TOLERANCE)
        self.assertLessEqual(yaw_err, DEFAULT_YAW_GOAL_TOLERANCE)
        # Robot maintained physical clearance from L-shaped wall!
        self.assertGreaterEqual(min_wall_clearance, 0.16)

        # Remaining stop-burst packets emit (0,0,0), then /cmd_vel goes completely silent.
        zero_count = 1  # already emitted on the arrival tick
        for _ in range(STOP_BURST_PACKETS + 5):
            clock['mono'] += dt
            res = engine.step(now_s=clock['mono'])
            if res.cmd_vel is not None:
                self.assertEqual(res.cmd_vel, (0.0, 0.0, 0.0))
                zero_count += 1
        self.assertEqual(zero_count, STOP_BURST_PACKETS)
        # Confirmed silent afterwards.
        clock['mono'] += dt
        self.assertIsNone(engine.step(now_s=clock['mono']).cmd_vel)

    def test_dynamic_scan_obstacle_triggers_replan_and_detours_to_goal(self):
        grid = _make_open_room_grid(80, 80, 0.05)  # 4m x 4m open room
        clock = {'mono': 50.0, 'wall': 1735300050.0}
        engine = NavigationEngine(
            replan_check_interval_s=0.10,
            replan_cooldown_s=0.20,
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/map', now_s=clock['mono'])

        robot_map = Pose2D(0.70, 2.00, 0.0)
        goal_pose = Pose2D(3.20, 2.00, 0.0)
        engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])

        self.assertTrue(engine.start_goal(goal_pose, name='门口', now_s=clock['mono']))
        self.assertEqual(engine.state, 'navigating')

        # Dynamic box placed directly on the straight path at x=1.7..2.1m, y=1.75..2.25m!
        dyn_obstacle = [(1.70, 1.75, 2.10, 2.25)]
        dt = 0.05
        obstacle_active = False
        for step_idx in range(700):
            clock['mono'] += dt
            clock['wall'] += dt
            engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
            if step_idx >= 15:
                obstacle_active = True
                scan = _simulate_lidar_obstacle_scan(robot_map, dyn_obstacle)
                engine.update_scan(scan, now_s=clock['mono'])

            res = engine.step(now_s=clock['mono'])
            if engine.state == 'succeeded':
                break
            self.assertIn(engine.state, ('navigating', 'replanning'))
            if res.cmd_vel is not None:
                vx, vy, wz = res.cmd_vel
                c = math.cos(robot_map.yaw)
                s = math.sin(robot_map.yaw)
                robot_map = Pose2D(
                    x=robot_map.x + (c * vx - s * vy) * dt,
                    y=robot_map.y + (s * vx + c * vy) * dt,
                    yaw=normalize_angle(robot_map.yaw + wz * dt),
                )
            if obstacle_active:
                # Never collide with dynamic obstacle box!
                inside_box = (1.70 <= robot_map.x <= 2.10) and (1.75 <= robot_map.y <= 2.25)
                self.assertFalse(inside_box, f'robot collided with dynamic box at {robot_map}')

        self.assertEqual(engine.state, 'succeeded')
        status = engine.status_dict(now_s=clock['mono'])
        self.assertGreaterEqual(status['replan_count'], 1)
        self.assertLessEqual(math.hypot(robot_map.x - goal_pose.x, robot_map.y - goal_pose.y), DEFAULT_XY_GOAL_TOLERANCE)

    def test_unresolvable_blockage_fails_cleanly_after_3_replan_attempts(self):
        # Narrow 0.8m corridor where a full-width dynamic wall blocks every path.
        data = [100] * (80 * 40)
        for gy in range(12, 28):
            for gx in range(4, 76):
                data[gy * 80 + gx] = 0
        grid = OccupancyGrid2D(80, 40, 0.05, 0.0, 0.0, data)
        clock = {'mono': 10.0, 'wall': 1735300010.0}
        engine = NavigationEngine(
            max_replan_attempts=3,
            replan_check_interval_s=0.05,
            replan_cooldown_s=0.15,
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/map', now_s=clock['mono'])
        robot_map = Pose2D(0.60, 1.00, 0.0)
        engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
        self.assertTrue(engine.start_goal(Pose2D(3.20, 1.00, 0.0), now_s=clock['mono']))

        # Seal corridor completely at x=1.6..1.8m across full height y=0.5..1.5m.
        wall_box = [(1.60, 0.50, 1.80, 1.50)]
        dt = 0.05
        for _ in range(80):
            clock['mono'] += dt
            engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
            engine.update_scan(_simulate_lidar_obstacle_scan(robot_map, wall_box), now_s=clock['mono'])
            engine.step(now_s=clock['mono'])
            if engine.state == 'failed':
                break

        self.assertEqual(engine.state, 'failed')
        status = engine.status_dict(now_s=clock['mono'])
        self.assertEqual(status['replan_count'], 3)
        self.assertIn('阻塞', status['message'])

    def test_multi_waypoint_route_skip_and_loop(self):
        grid = _make_open_room_grid(80, 80, 0.05)
        clock = {'mono': 0.0, 'wall': 1735300000.0}
        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/map', now_s=clock['mono'])
        robot_map = Pose2D(1.0, 1.0, 0.0)
        engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])

        # 3-waypoint non-loop route via /nav/command JSON (both "cmd" and "action" supported).
        cmd = json.dumps(
            {
                'cmd': 'navigate_waypoints',
                'waypoints': [
                    {'id': 'w1', 'name': 'A', 'x': 1.6, 'y': 1.0, 'yaw': 0.0},
                    {'id': 'w2', 'name': 'B', 'x': 2.8, 'y': 2.8, 'yaw': 0.0},
                    {'id': 'w3', 'name': 'C', 'x': 2.1, 'y': 1.0, 'yaw': 0.0},
                ],
                'loop': False,
            }
        )
        ok, _, _ = engine.handle_command_json(cmd, now_s=clock['mono'])
        self.assertTrue(ok)
        self.assertEqual(engine.status_dict(now_s=clock['mono'])['current_waypoint_index'], 0)
        self.assertEqual(engine.status_dict(now_s=clock['mono'])['total_waypoints'], 3)

        dt = 0.05
        skipped_b = False
        for _ in range(500):
            clock['mono'] += dt
            engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
            res = engine.step(now_s=clock['mono'])
            st = engine.status_dict(now_s=clock['mono'])
            if st['current_waypoint_index'] == 1 and not skipped_b:
                # Immediately skip waypoint B -> should jump to C (index 2).
                skipped_b = True
                ok_skip, _, _ = engine.handle_command_json('{"action":"skip_waypoint"}', now_s=clock['mono'])
                self.assertTrue(ok_skip)
                self.assertEqual(engine.status_dict(now_s=clock['mono'])['current_waypoint_index'], 2)
                self.assertEqual(engine.status_dict(now_s=clock['mono'])['goal_name'], 'C')
                continue
            if engine.state == 'succeeded':
                break
            if res.cmd_vel is not None:
                vx, vy, wz = res.cmd_vel
                c, s = math.cos(robot_map.yaw), math.sin(robot_map.yaw)
                robot_map = Pose2D(
                    robot_map.x + (c * vx - s * vy) * dt,
                    robot_map.y + (s * vx + c * vy) * dt,
                    normalize_angle(robot_map.yaw + wz * dt),
                )

        self.assertTrue(skipped_b)
        self.assertEqual(engine.state, 'succeeded')
        self.assertLessEqual(math.hypot(robot_map.x - 2.1, robot_map.y - 1.0), DEFAULT_XY_GOAL_TOLERANCE)

        # Looping 2-waypoint route genuinely drives robot -> P1 (0) -> P2 (1) -> wraps to P1 (0).
        loop_ok = engine.start_waypoints(
            [
                NavGoal(Pose2D(2.5, 1.0, 0.0), name='P1'),
                NavGoal(Pose2D(2.5, 1.5, math.pi / 2.0), name='P2'),
            ],
            loop=True,
            now_s=clock['mono'],
        )
        self.assertTrue(loop_ok)
        visited_indices: list[int] = [engine.status_dict(now_s=clock['mono'])['current_waypoint_index']]
        for _ in range(500):
            clock['mono'] += dt
            engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
            res = engine.step(now_s=clock['mono'])
            idx = engine.status_dict(now_s=clock['mono'])['current_waypoint_index']
            if visited_indices[-1] != idx:
                visited_indices.append(idx)
            if len(visited_indices) >= 3:
                break
            if res.cmd_vel is not None:
                vx, vy, wz = res.cmd_vel
                c, s = math.cos(robot_map.yaw), math.sin(robot_map.yaw)
                robot_map = Pose2D(
                    robot_map.x + (c * vx - s * vy) * dt,
                    robot_map.y + (s * vx + c * vy) * dt,
                    normalize_angle(robot_map.yaw + wz * dt),
                )
        self.assertEqual(visited_indices[:3], [0, 1, 0])
        self.assertEqual(engine.state, 'navigating')

    def test_manual_override_pause_resume_and_missing_prerequisites(self):
        clock = {'mono': 1.0, 'wall': 1735300001.0}
        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )

        # Missing map -> fails cleanly.
        self.assertFalse(engine.start_goal(Pose2D(1.0, 1.0, 0.0), now_s=clock['mono']))
        self.assertEqual(engine.state, 'failed')
        self.assertIn('地图', engine.status_dict(now_s=clock['mono'])['message'])

        # Map loaded, TF still missing -> fails cleanly.
        grid = _make_open_room_grid(60, 60, 0.05)
        engine.update_map(grid, topic='/map', now_s=clock['mono'])
        self.assertFalse(engine.start_goal(Pose2D(1.0, 1.0, 0.0), now_s=clock['mono']))
        self.assertEqual(engine.state, 'failed')
        self.assertIn('TF', engine.status_dict(now_s=clock['mono'])['message'])

        # Provide TF and start navigating.
        robot_map = Pose2D(0.8, 1.5, 0.0)
        goal = Pose2D(2.0, 1.5, 0.0)
        engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
        self.assertTrue(engine.start_goal(goal, name='充电点', now_s=clock['mono']))

        # Pause emits stop-burst then goes completely silent.
        ok_p, _ = engine.set_paused(True, now_s=clock['mono'])
        self.assertTrue(ok_p)
        self.assertEqual(engine.state, 'paused')
        burst = []
        for _ in range(STOP_BURST_PACKETS + 2):
            clock['mono'] += 0.05
            burst.append(engine.step(now_s=clock['mono']).cmd_vel)
        self.assertEqual(burst[:STOP_BURST_PACKETS], [(0.0, 0.0, 0.0)] * STOP_BURST_PACKETS)
        self.assertEqual(burst[STOP_BURST_PACKETS:], [None, None])

        # Resume replans and drives again.
        engine.update_direct_map_to_base(robot_map, now_s=clock['mono'])
        ok_r, _ = engine.set_paused(False, now_s=clock['mono'])
        self.assertTrue(ok_r)
        self.assertEqual(engine.state, 'navigating')
        clock['mono'] += 0.05
        step_res = engine.step(now_s=clock['mono'])
        self.assertIsNotNone(step_res.cmd_vel)
        self.assertGreater(step_res.cmd_vel[0], 0.0)

        # Manual joystick override cancels immediately and stays SILENT (no zero fighting!).
        self.assertTrue(engine.handle_manual_override())
        self.assertEqual(engine.state, 'canceled')
        clock['mono'] += 0.05
        self.assertIsNone(engine.step(now_s=clock['mono']).cmd_vel)

    def test_shanwan_2563_0575_axis2_and_xbox_trigger_detection(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            sysfs = Path(tmpdir)
            id_dir = sysfs / 'js0' / 'device' / 'id'
            id_dir.mkdir(parents=True)

            # USB 2563:0575 gamepad -> RX is axis 2, RY is axis 3.
            (id_dir / 'vendor').write_text('2563\n', encoding='utf-8')
            (id_dir / 'product').write_text('0575\n', encoding='utf-8')
            shanwan_axes = detect_joystick_stick_axes('/dev/input/js0', sysfs_root=sysfs)
            self.assertEqual(shanwan_axes, (0, 1, 2, 3))
            # Turning right stick on axis 2 triggers manual override!
            self.assertTrue(is_joy_stick_active([0.0, 0.0, 0.65, 0.0, 0.0, 0.0], shanwan_axes))
            self.assertFalse(is_joy_stick_active([0.0, 0.0, 0.05, 0.0, 0.0, 0.0], shanwan_axes))

            # Xbox 360 / X-Input -> RX=3, RY=4; idle triggers at axes 2 & 5 (+1.0) must NOT trigger.
            (id_dir / 'vendor').write_text('045e\n', encoding='utf-8')
            (id_dir / 'product').write_text('028e\n', encoding='utf-8')
            xbox_axes = detect_joystick_stick_axes('/dev/input/js0', sysfs_root=sysfs)
            self.assertEqual(xbox_axes, (0, 1, 3, 4))
            self.assertFalse(is_joy_stick_active([0.0, 0.0, 1.0, 0.0, 0.0, 1.0], xbox_axes))
            self.assertTrue(is_joy_stick_active([0.0, 0.0, 1.0, -0.5, 0.0, 1.0], xbox_axes))

            # Missing sysfs falls back safely to Xbox default (0, 1, 3, 4).
            self.assertEqual(
                detect_joystick_stick_axes('/dev/input/js9', sysfs_root=sysfs),
                (0, 1, 3, 4),
            )

    def test_manual_override_nav_command_is_silent_while_cancel_emits_stop_burst(self):
        grid = _make_open_room_grid(60, 60, 0.05)
        clock = {'mono': 10.0, 'wall': 1735300010.0}
        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/map', now_s=clock['mono'])
        engine.update_direct_map_to_base(Pose2D(0.8, 1.5, 0.0), now_s=clock['mono'])

        # 1) App virtual-joystick takeover via {"cmd": "manual_override"} -> immediate silent handoff.
        self.assertTrue(engine.start_goal(Pose2D(2.2, 1.5, 0.0), now_s=clock['mono']))
        clock['mono'] += 0.05
        self.assertIsNotNone(engine.step(now_s=clock['mono']).cmd_vel)

        ok, msg, changed = engine.handle_command_json('{"cmd":"manual_override"}', now_s=clock['mono'])
        self.assertTrue(ok)
        self.assertFalse(changed)
        self.assertIn('手动', msg)
        self.assertEqual(engine.state, 'canceled')
        self.assertEqual(engine.active_path, [])
        clock['mono'] += 0.05
        self.assertIsNone(engine.step(now_s=clock['mono']).cmd_vel)

        # 2) Explicit cancel service (E-Stop / Cancel button) still emits full 4-packet zero stop-burst.
        self.assertTrue(engine.start_goal(Pose2D(2.2, 1.5, 0.0), now_s=clock['mono']))
        clock['mono'] += 0.05
        self.assertIsNotNone(engine.step(now_s=clock['mono']).cmd_vel)

        ok_c, _ = engine.cancel('导航已取消', send_stop_burst=True)
        self.assertTrue(ok_c)
        self.assertEqual(engine.state, 'canceled')
        burst = []
        for _ in range(STOP_BURST_PACKETS + 2):
            clock['mono'] += 0.05
            burst.append(engine.step(now_s=clock['mono']).cmd_vel)
        self.assertEqual(burst[:STOP_BURST_PACKETS], [(0.0, 0.0, 0.0)] * STOP_BURST_PACKETS)
        self.assertEqual(burst[STOP_BURST_PACKETS:], [None, None])

    def test_mode_change_cancels_nav_and_clears_stale_map_and_tf(self):
        grid = _make_open_room_grid(60, 60, 0.05)
        clock = {'mono': 10.0, 'wall': 1735300010.0}
        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_map(grid, topic='/rtabmap/grid_map', now_s=clock['mono'])
        engine.update_map_to_odom(Pose2D(0.0, 0.0, 0.0), now_s=clock['mono'])
        engine.update_odom_pose(Pose2D(0.8, 1.5, 0.0), now_s=clock['mono'])

        # Initial latched mode 'loc_3d' when prev_mode == 'unknown' preserves active map/TF.
        self.assertFalse(engine.handle_mode_change('loc_3d'))
        self.assertTrue(engine.map_ready)
        self.assertTrue(engine.tf_ready(now_s=clock['mono']))

        # Start navigating, then switch mode to 'idle' -> cancels with stop-burst & clears map/TF!
        self.assertTrue(engine.start_goal(Pose2D(2.0, 1.5, 0.0), now_s=clock['mono']))
        self.assertTrue(engine.handle_mode_change('idle'))
        self.assertEqual(engine.state, 'canceled')
        self.assertFalse(engine.map_ready)
        self.assertIsNone(engine.map_topic)
        self.assertFalse(engine.tf_ready(now_s=clock['mono']))
        self.assertIn('idle', engine.status_dict(now_s=clock['mono'])['message'])

        burst = []
        for _ in range(STOP_BURST_PACKETS + 2):
            clock['mono'] += 0.05
            burst.append(engine.step(now_s=clock['mono']).cmd_vel)
        self.assertEqual(burst[:STOP_BURST_PACKETS], [(0.0, 0.0, 0.0)] * STOP_BURST_PACKETS)
        self.assertEqual(burst[STOP_BURST_PACKETS:], [None, None])

        # Re-populate in slam_2d (idle -> slam_2d does not wipe), start nav, switch to 'follow' ->
        # cancels SILENTLY (no stop-burst!) so follow controller isn't fought on /cmd_vel.
        self.assertFalse(engine.handle_mode_change('slam_2d'))
        engine.update_map(grid, topic='/map', now_s=clock['mono'])
        engine.update_direct_map_to_base(Pose2D(0.8, 1.5, 0.0), now_s=clock['mono'])
        self.assertTrue(engine.start_goal(Pose2D(2.0, 1.5, 0.0), now_s=clock['mono']))

        self.assertTrue(engine.handle_mode_change('follow'))
        self.assertEqual(engine.state, 'canceled')
        self.assertFalse(engine.map_ready)
        self.assertFalse(engine.tf_ready(now_s=clock['mono']))
        clock['mono'] += 0.05
        self.assertIsNone(engine.step(now_s=clock['mono']).cmd_vel)

        # Direct switch between map modes (loc_3d -> slam_2d) still wipes stale map/TF.
        self.assertFalse(engine.handle_mode_change('loc_3d'))
        engine.update_map(grid, topic='/rtabmap/grid_map', now_s=clock['mono'])
        engine.update_direct_map_to_base(Pose2D(0.8, 1.5, 0.0), now_s=clock['mono'])
        self.assertTrue(engine.map_ready)
        self.assertTrue(engine.handle_mode_change('slam_2d'))
        self.assertFalse(engine.map_ready)
        self.assertFalse(engine.tf_ready(now_s=clock['mono']))

    def test_idle_to_loc_2d_preserves_early_latched_map_and_reloads_cleanly_via_idle(self):
        grid_a = _make_open_room_grid(60, 60, 0.05)
        grid_b = _make_open_room_grid(80, 80, 0.05)
        clock = {'mono': 20.0, 'wall': 1735300020.0}
        engine = NavigationEngine(
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )

        # Start in idle.
        engine.handle_mode_change('idle')
        self.assertFalse(engine.map_ready)
        self.assertFalse(engine.tf_ready(now_s=clock['mono']))

        # During supervisor_node._start_mode()'s 0.5s settle window, localization_slam_toolbox_node
        # publishes its single latched /map and map->odom TF BEFORE /mode/status='loc_2d' arrives.
        engine.update_map(grid_a, topic='/map', now_s=clock['mono'])
        engine.update_map_to_odom(Pose2D(0.1, 0.2, 0.0), now_s=clock['mono'])
        engine.update_odom_pose(Pose2D(1.0, 1.0, 0.0), now_s=clock['mono'])

        # /mode/status='loc_2d' arrives 50ms later -> MUST preserve map_ready & tf_ready!
        self.assertFalse(engine.handle_mode_change('loc_2d'))
        self.assertTrue(engine.map_ready)
        self.assertEqual(engine.map_topic, '/map')
        self.assertTrue(engine.tf_ready(now_s=clock['mono']))

        # Reloading loc_2d (map A -> map B): supervisor emits 'idle' after stopping map A,
        # which clears map A & TF; then map B latches before 'loc_2d' and is preserved!
        self.assertTrue(engine.handle_mode_change('idle'))
        self.assertFalse(engine.map_ready)
        self.assertFalse(engine.tf_ready(now_s=clock['mono']))

        clock['mono'] += 0.2
        engine.update_map(grid_b, topic='/map', now_s=clock['mono'])
        engine.update_map_to_odom(Pose2D(0.0, 0.0, 0.0), now_s=clock['mono'])
        engine.update_odom_pose(Pose2D(1.5, 1.5, 0.0), now_s=clock['mono'])
        self.assertFalse(engine.handle_mode_change('loc_2d'))
        self.assertTrue(engine.map_ready)
        self.assertTrue(engine.tf_ready(now_s=clock['mono']))
        self.assertEqual(engine._static_costmap.width, 80)

    def test_idle_map_rebuild_throttling_and_immediate_flush_on_plan(self):
        grid1 = _make_open_room_grid(60, 60, 0.05)
        # Second grid adds a solid wall at x=1.5m (gx=30) spanning y=0.5..2.5m.
        data2 = list(grid1.data)
        for gy in range(10, 50):
            data2[gy * 60 + 30] = 100
        grid2 = OccupancyGrid2D(60, 60, 0.05, 0.0, 0.0, data2)

        clock = {'mono': 100.0, 'wall': 1735300100.0}
        engine = NavigationEngine(
            min_map_rebuild_interval_s=2.0,
            mono_clock_fn=lambda: clock['mono'],
            wall_clock_fn=lambda: clock['wall'],
        )
        engine.update_direct_map_to_base(Pose2D(0.8, 1.5, 0.0), now_s=clock['mono'])

        with mock.patch('mentorpi_nav.nav_node.Costmap2D', wraps=Costmap2D) as cm_cls:
            # First map always builds immediately.
            engine.update_map(grid1, topic='/rtabmap/grid_map', now_s=100.0)
            self.assertEqual(cm_cls.call_count, 1)

            # 2 Hz updates during idle (< 2.0s) are cached as pending without rebuilding Costmap2D.
            engine.update_map(grid2, topic='/rtabmap/grid_map', now_s=100.5)
            engine.update_map(grid2, topic='/rtabmap/grid_map', now_s=101.0)
            engine.update_map(grid2, topic='/rtabmap/grid_map', now_s=101.5)
            self.assertEqual(cm_cls.call_count, 1)

            # Starting navigation flushes the pending grid immediately before planning!
            ok = engine.start_goal(Pose2D(2.2, 1.5, 0.0), now_s=101.6)
            self.assertTrue(ok)
            self.assertEqual(cm_cls.call_count, 2)
            # Planned path MUST detour around the wall in grid2 (never pass through gx=30, gy=10..49).
            for wp in engine.active_path:
                gx = math.floor(wp.x / 0.05)
                gy = math.floor(wp.y / 0.05)
                self.assertFalse(gx == 30 and 10 <= gy < 50, f'path cut through flushed grid2 wall at {wp}')

            # While actively navigating, map updates rebuild immediately (no 2s throttle).
            engine.update_map(grid1, topic='/rtabmap/grid_map', now_s=102.0)
            self.assertEqual(cm_cls.call_count, 3)

            # After canceling to idle, updates >= 2.0s apart rebuild, < 2.0s throttle.
            engine.cancel()
            engine.update_map(grid2, topic='/rtabmap/grid_map', now_s=102.5)
            self.assertEqual(cm_cls.call_count, 3)
            engine.update_map(grid2, topic='/rtabmap/grid_map', now_s=104.1)
            self.assertEqual(cm_cls.call_count, 4)


class TestWaypointStoreAndCommands(unittest.TestCase):
    def test_atomic_persistence_crud_and_command_dispatch(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            wp_path = Path(tmpdir) / 'nested' / 'maps' / 'waypoints.json'
            store = WaypointStore(wp_path)
            self.assertEqual(store.list_waypoints(), [])

            engine = NavigationEngine(waypoint_store=store)

            # Save via /nav/command using "cmd" + nested "waypoint"
            ok, _, changed = engine.handle_command_json(
                json.dumps(
                    {
                        'cmd': 'save_waypoint',
                        'waypoint': {
                            'id': 'wp_living',
                            'name': '客厅',
                            'x': 1.23456,
                            'y': -0.5,
                            'yaw': 1.5708,
                            'created_at': 1735300000.0,
                        },
                    }
                )
            )
            self.assertTrue(ok)
            self.assertTrue(changed)
            self.assertTrue(wp_path.exists())
            # No leftover temp files in directory.
            self.assertEqual([p.name for p in wp_path.parent.iterdir()], ['waypoints.json'])

            # Rename via /nav/command using "action" alias
            ok, _, changed = engine.handle_command_json(
                json.dumps({'action': 'rename_waypoint', 'id': 'wp_living', 'name': '大客厅'})
            )
            self.assertTrue(ok)
            self.assertTrue(changed)

            # Reload from disk in fresh store instance -> verifies atomic JSON persistence.
            reloaded = WaypointStore(wp_path)
            wps = reloaded.list_waypoints()
            self.assertEqual(len(wps), 1)
            self.assertEqual(wps[0]['id'], 'wp_living')
            self.assertEqual(wps[0]['name'], '大客厅')
            self.assertEqual(wps[0]['x'], 1.2346)
            self.assertEqual(wps[0]['y'], -0.5)

            # Validation rejects empty name and NaN coordinates.
            with self.assertRaises(ValueError):
                reloaded.save_waypoint(name='   ', x=0.0, y=0.0, yaw=0.0)
            with self.assertRaises(ValueError):
                reloaded.save_waypoint(name='bad', x=float('nan'), y=0.0, yaw=0.0)

            # Delete via /nav/command
            ok, _, changed = engine.handle_command_json(
                json.dumps({'cmd': 'delete_waypoint', 'id': 'wp_living'})
            )
            self.assertTrue(ok)
            self.assertTrue(changed)
            self.assertEqual(json.loads(store.to_json()), {'waypoints': []})

            # Corrupt file degrades gracefully on reload.
            wp_path.write_text('{not valid json', encoding='utf-8')
            corrupt_store = WaypointStore(wp_path)
            self.assertEqual(corrupt_store.list_waypoints(), [])
            self.assertIsNotNone(corrupt_store.load_error)


if __name__ == '__main__':
    unittest.main()
