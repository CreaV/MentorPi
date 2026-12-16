"""Unit tests for mentorpi_follow core algorithms (pure Python + numpy, no ROS required)."""
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

# Allow running directly via `python3 -m unittest` without colcon install
PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from mentorpi_follow.controller import DualLoopFollowController
from mentorpi_follow.range_fusion import RangeFusion
from mentorpi_follow.tracker import PersonTracker, bhattacharyya_similarity
from mentorpi_follow.types import Detection2D, FollowState, LaserScanData, OdomPose


def make_scan(
    objects: list[tuple[float, float, float]],
    *,
    num_beams: int = 360,
    bg_range: float = 8.0,
) -> LaserScanData:
    """Create synthetic 360-deg LaserScan with objects = [(center_rad, half_width_rad, range_m)]."""
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / num_beams
    ranges = np.full(num_beams, bg_range, dtype=np.float32)
    for idx in range(num_beams):
        ang = angle_min + idx * angle_inc
        for c_ang, half_w, r in objects:
            diff = (ang - c_ang + math.pi) % (2.0 * math.pi) - math.pi
            if abs(diff) <= half_w:
                ranges[idx] = min(ranges[idx], r)
    return LaserScanData(
        angle_min=angle_min,
        angle_increment=angle_inc,
        range_min=0.05,
        range_max=12.0,
        ranges=ranges,
        stamp=1.0,
    )


def make_det(cx: float, cy: float = 240.0, h: float = 260.0, w: float = 110.0,
             score: float = 0.85, appearance: np.ndarray | None = None) -> Detection2D:
    return Detection2D(
        x_min=cx - 0.5 * w,
        y_min=cy - 0.5 * h,
        x_max=cx + 0.5 * w,
        y_max=cy + 0.5 * h,
        score=score,
        img_w=640,
        img_h=480,
        appearance=appearance,
    )


class TestRangeFusion(unittest.TestCase):
    def setUp(self):
        self.rf = RangeFusion()

    def test_tier1_gemini_depth_preferred_in_front(self):
        depth = np.full((480, 640), 3.8, dtype=np.float32)
        # Person standing at 1.4m straight ahead in depth image
        depth[80:360, 270:370] = 1.40
        scan = make_scan([(0.0, math.radians(4.0), 1.55)])
        meas = self.rf.estimate(0.0, make_det(320.0), depth_image_m=depth, scan=scan)
        self.assertEqual(meas.source, 'depth')
        self.assertAlmostEqual(meas.distance_m, 1.40 + self.rf.depth_offset_x_m, delta=0.05)

    def test_tier2_lidar_used_outside_stereo_fov_and_rejects_wall(self):
        # Person at +75 deg left (well outside Gemini 2 +/-31 deg HFOV!) at 1.8m;
        # wide background wall behind at 3.2m.
        depth = np.full((480, 640), 1.0, dtype=np.float32)
        target_ang = math.radians(75.0)
        scan = make_scan([
            (target_ang, math.radians(3.5), 1.80),   # leg cluster ~0.22m wide
            (target_ang, math.radians(25.0), 3.20),  # wide wall >1.5m wide
        ])
        meas = self.rf.estimate(target_ang, make_det(320.0), depth_image_m=depth, scan=scan)
        self.assertEqual(meas.source, 'lidar')
        self.assertAlmostEqual(meas.distance_m, 1.80, delta=0.06)

    def test_tier3_mono_bbox_fallback_when_depth_and_lidar_unavailable(self):
        det = make_det(320.0, h=300.0)
        meas = self.rf.estimate(math.radians(60.0), det, depth_image_m=None, scan=None)
        self.assertEqual(meas.source, 'mono_bbox')
        self.assertGreater(meas.distance_m, 1.5)
        self.assertGreater(meas.sigma_m, self.rf.sigma_lidar_m)


class TestPersonTracker(unittest.TestCase):
    def test_odom_tracking_survives_robot_rotation(self):
        """Stationary person at odom (2.0, 0.0) stays locked while robot spins +45 deg."""
        rf = RangeFusion()
        tracker = PersonTracker(rf, acquire_frames=2)
        tracker.start()

        # Acquire person straight ahead at (2.0, 0.0)
        for i in range(3):
            t = 1.0 + i * 0.1
            odom = OdomPose(0.0, 0.0, 0.0)
            scan = make_scan([(0.0, math.radians(4.0), 2.0)])
            est = tracker.step(t, [make_det(320.0)], odom, gimbal_yaw_rad=0.0, scan=scan)
        self.assertEqual(est.state, FollowState.TRACKING)
        self.assertAlmostEqual(est.x_odom, 2.0, delta=0.15)
        self.assertAlmostEqual(est.y_odom, 0.0, delta=0.15)

        # Robot rotates CCW by +45 deg; gimbal counter-pans -45 deg to keep person centered
        yaw_robot = math.radians(45.0)
        odom_rot = OdomPose(0.0, 0.0, yaw_robot, wz=0.8)
        scan_rot = make_scan([(-yaw_robot, math.radians(4.0), 2.0)])
        est2 = tracker.step(1.4, [make_det(320.0)], odom_rot, gimbal_yaw_rad=-yaw_robot, scan=scan_rot)
        self.assertEqual(est2.state, FollowState.TRACKING)
        self.assertAlmostEqual(est2.x_odom, 2.0, delta=0.20)
        self.assertAlmostEqual(est2.y_odom, 0.0, delta=0.20)
        self.assertAlmostEqual(est2.bearing_base_rad, -yaw_robot, delta=0.12)

    def test_appearance_reid_prevents_switching_to_passerby(self):
        """Red-shirt target stays locked when blue-shirt passerby crosses closer."""
        rf = RangeFusion()
        tracker = PersonTracker(rf, acquire_frames=2, min_appearance_sim=0.45)
        tracker.start()

        red_hist = np.zeros(16, dtype=np.float32)
        red_hist[0] = 0.7
        red_hist[13] = 0.3
        blue_hist = np.zeros(16, dtype=np.float32)
        blue_hist[7] = 0.7
        blue_hist[14] = 0.3
        self.assertLess(bhattacharyya_similarity(red_hist, blue_hist), 0.1)

        odom = OdomPose(0.0, 0.0, 0.0)
        scan = make_scan([(0.0, math.radians(4.0), 1.8)])
        for i in range(3):
            tracker.step(1.0 + i * 0.1, [make_det(320.0, appearance=red_hist)], odom, 0.0, scan=scan)
        self.assertEqual(tracker.state, FollowState.TRACKING)

        # Passerby in blue crosses near center while red target shifts slightly right
        det_passerby = make_det(315.0, appearance=blue_hist)
        det_target = make_det(390.0, appearance=red_hist)
        est = tracker.step(1.4, [det_passerby, det_target], odom, 0.0, scan=scan)
        self.assertEqual(est.state, FollowState.TRACKING)
        self.assertIsNotNone(est.matched_detection)
        self.assertAlmostEqual(est.matched_detection.cx, 390.0)

    def test_state_transitions_tracking_coasting_searching_lost(self):
        rf = RangeFusion()
        tracker = PersonTracker(rf, acquire_frames=1, coast_timeout_s=0.5, search_timeout_s=1.0)
        tracker.start()
        odom = OdomPose(0.0, 0.0, 0.0)
        scan = make_scan([(math.radians(20.0), math.radians(4.0), 1.6)])

        # Lock on person on the left
        est = tracker.step(1.0, [make_det(180.0)], odom, 0.0, scan=scan)
        self.assertEqual(est.state, FollowState.TRACKING)
        self.assertGreater(est.last_bearing_sign, 0.0)

        # Disappear -> COASTING -> SEARCHING -> LOST
        est_coast = tracker.step(1.3, [], odom, 0.0, scan=None)
        self.assertEqual(est_coast.state, FollowState.COASTING)
        est_search = tracker.step(1.8, [], odom, 0.0, scan=None)
        self.assertEqual(est_search.state, FollowState.SEARCHING)
        est_lost = tracker.step(3.0, [], odom, 0.0, scan=None)
        self.assertEqual(est_lost.state, FollowState.LOST)


class TestDualLoopController(unittest.TestCase):
    def test_gimbal_visual_servo_moves_toward_person_and_respects_limits(self):
        ctrl = DualLoopFollowController(gimbal_yaw_sign=-1.0, gimbal_pitch_sign=-1.0)
        rf = RangeFusion()
        tracker = PersonTracker(rf, acquire_frames=1)
        tracker.start()
        odom = OdomPose(0.0, 0.0, 0.0)
        scan = make_scan([(math.radians(25.0), math.radians(4.0), 2.0)])

        # Person on LEFT of image (cx=120 < 320) -> REP-103 yaw must increase (+left)
        # With gimbal_yaw_sign=-1.0, servo angle decreases below 90 deg to turn left.
        est = tracker.step(1.0, [make_det(120.0, cy=120.0)], odom, 0.0, scan=scan)
        g, c = ctrl.compute(est, dt=0.05, robot_wz_rad=0.0, scan=scan)
        self.assertLess(g.yaw_deg, 90.0)
        self.assertGreater(c.wz, 0.0)  # base turns CCW (+wz) toward left person
        self.assertGreater(c.vx, 0.0)  # base advances toward 2.0m target

        # Repeatedly drive right to confirm soft limit clamp
        for _ in range(40):
            est_r = tracker.step(1.1, [make_det(620.0, cy=460.0)], odom, 0.0, scan=scan)
            g, _ = ctrl.compute(est_r, dt=0.05)
        self.assertLessEqual(g.yaw_deg, ctrl.gimbal_yaw_max_deg)
        self.assertGreaterEqual(g.pitch_deg, ctrl.gimbal_pitch_min_deg)

    def test_verified_hardware_positive_gimbal_signs(self):
        """Verified 2026-12-16 hardware signs (+1/+1): person left -> yaw>90, person high -> pitch<90."""
        ctrl = DualLoopFollowController(gimbal_yaw_sign=1.0, gimbal_pitch_sign=1.0)
        rf = RangeFusion()
        tracker = PersonTracker(rf, acquire_frames=1)
        tracker.start()
        odom = OdomPose(0.0, 0.0, 0.0)
        scan = make_scan([(math.radians(20.0), math.radians(4.0), 1.8)])
        # Person on LEFT (cx=120) and ABOVE center (cy=80)
        est = tracker.step(1.0, [make_det(120.0, cy=80.0)], odom, 0.0, scan=scan)
        g, _ = ctrl.compute(est, dt=0.05, robot_wz_rad=0.0, scan=scan)
        self.assertGreater(g.yaw_deg, 90.0)    # pan left
        self.assertLess(g.pitch_deg, 90.0)     # tilt up

    def test_search_mode_stops_forward_and_sweeps_gimbal(self):
        ctrl = DualLoopFollowController()
        from mentorpi_follow.types import TargetEstimate
        est = TargetEstimate(
            state=FollowState.SEARCHING,
            time_since_seen=1.4,
            last_bearing_sign=1.0,
        )
        yaws = []
        for i in range(30):
            est.time_since_seen = 1.4 + i * 0.1
            g, c = ctrl.compute(est, dt=0.1)
            self.assertEqual(c.vx, 0.0)
            yaws.append(g.yaw_deg)
        # Verify gimbal actually swept across a wide range
        self.assertGreater(max(yaws) - min(yaws), 40.0)

    def test_reactive_sidestep_avoids_front_left_obstacle(self):
        ctrl = DualLoopFollowController(enable_reactive_sidestep=True)
        from mentorpi_follow.types import TargetEstimate
        est = TargetEstimate(
            state=FollowState.TRACKING,
            bearing_base_rad=0.0,
            distance_m=2.2,
            range_source='depth',
        )
        # Chair leg on front-left at +30 deg, 0.40 m -> should bias right (vy < 0)
        scan = make_scan([(math.radians(30.0), math.radians(5.0), 0.40)])
        _, c = ctrl.compute(est, dt=0.05, scan=scan)
        self.assertGreater(c.vx, 0.0)
        self.assertLess(c.vy, 0.0)

    def test_lost_stops_base_safely(self):
        ctrl = DualLoopFollowController()
        from mentorpi_follow.types import TargetEstimate
        est = TargetEstimate(state=FollowState.LOST)
        _, c = ctrl.compute(est, dt=0.05)
        self.assertEqual((c.vx, c.vy, c.wz), (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
