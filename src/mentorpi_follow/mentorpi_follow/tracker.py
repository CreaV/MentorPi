"""Odom-frame 2D Kalman tracker with lightweight HSV appearance re-association.

Why track in the `odom` world frame instead of image pixels?
  When the mecanum base rotates or the 2-DOF gimbal pans, a stationary person
  sweeps rapidly across image pixels and body-frame polar coordinates. In `odom`
  frame, a person's position (x, y) evolves smoothly at walking speed (<=1.5 m/s),
  making multi-person association, brief-occlusion coasting, and corner search
  dramatically more reliable.
"""
from __future__ import annotations

import math
from typing import Optional
import numpy as np

from .range_fusion import RangeFusion, wrap_pi
from .types import (
    Detection2D,
    FollowState,
    LaserScanData,
    OdomPose,
    TargetEstimate,
)


def bhattacharyya_similarity(h1: Optional[np.ndarray], h2: Optional[np.ndarray]) -> float:
    """Return similarity in [0, 1] (1 = identical distributions)."""
    if h1 is None or h2 is None or h1.size == 0 or h1.shape != h2.shape:
        return 0.5  # neutral when appearance descriptor unavailable
    s1 = float(np.sum(h1))
    s2 = float(np.sum(h2))
    if s1 <= 1e-9 or s2 <= 1e-9:
        return 0.5
    p = np.clip(h1 / s1, 0.0, 1.0)
    q = np.clip(h2 / s2, 0.0, 1.0)
    return float(np.clip(np.sum(np.sqrt(p * q)), 0.0, 1.0))


class PersonTracker:
    """State-machine + odom-frame CV Kalman tracker for locked person following."""

    def __init__(
        self,
        range_fusion: RangeFusion,
        *,
        mono_fx_px: float = 520.0,
        acquire_frames: int = 3,
        coast_timeout_s: float = 1.2,
        search_timeout_s: float = 5.0,
        max_assoc_dist_m: float = 1.35,
        min_appearance_sim: float = 0.42,
        appearance_ema_alpha: float = 0.06,
        process_noise_accel: float = 0.8,
        max_person_speed_mps: float = 2.0,
    ):
        self.range_fusion = range_fusion
        self.mono_fx_px = mono_fx_px
        self.acquire_frames = max(1, acquire_frames)
        self.coast_timeout_s = coast_timeout_s
        self.search_timeout_s = search_timeout_s
        self.max_assoc_dist_m = max_assoc_dist_m
        self.min_appearance_sim = min_appearance_sim
        self.appearance_ema_alpha = appearance_ema_alpha
        self.process_noise_accel = process_noise_accel
        self.max_person_speed_mps = max_person_speed_mps

        # Kalman filter state: [x, y, vx, vy] in odom frame
        self._x = np.zeros(4, dtype=float)
        self._P = np.eye(4, dtype=float) * 1.0
        self._initialized = False

        self._state = FollowState.IDLE
        self._acquire_streak = 0
        self._last_seen_t = 0.0
        self._last_update_t: Optional[float] = None
        self._last_range_source = 'none'
        self._last_bearing_sign = 1.0
        self._appearance: Optional[np.ndarray] = None

    @property
    def state(self) -> FollowState:
        return self._state

    def start(self) -> None:
        self.reset()
        self._state = FollowState.ACQUIRING

    def stop(self) -> None:
        self.reset()
        self._state = FollowState.IDLE

    def reset(self) -> None:
        self._x[:] = 0.0
        self._P = np.eye(4, dtype=float)
        self._initialized = False
        self._acquire_streak = 0
        self._last_seen_t = 0.0
        self._last_update_t = None
        self._last_range_source = 'none'
        self._appearance = None
        if self._state != FollowState.IDLE:
            self._state = FollowState.ACQUIRING

    # ------- geometry helpers -------

    def detection_bearing_base(self, det: Detection2D, gimbal_yaw_rad: float) -> float:
        """Target azimuth in base_link frame (+left / CCW, radians)."""
        dx_px = det.cx - 0.5 * det.img_w
        cam_bearing = -math.atan2(dx_px, self.mono_fx_px)
        return wrap_pi(gimbal_yaw_rad + cam_bearing)

    @staticmethod
    def base_to_odom(bearing_rad: float, dist_m: float, odom: OdomPose) -> tuple[float, float]:
        bx = dist_m * math.cos(bearing_rad)
        by = dist_m * math.sin(bearing_rad)
        c = math.cos(odom.yaw)
        s = math.sin(odom.yaw)
        return (odom.x + c * bx - s * by, odom.y + s * bx + c * by)

    @staticmethod
    def odom_to_base_polar(x_odom: float, y_odom: float, odom: OdomPose) -> tuple[float, float]:
        dx = x_odom - odom.x
        dy = y_odom - odom.y
        c = math.cos(odom.yaw)
        s = math.sin(odom.yaw)
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        return math.atan2(by, bx), math.hypot(bx, by)

    # ------- Kalman predict / update -------

    def _kf_init(self, x_o: float, y_o: float, sigma_m: float) -> None:
        self._x = np.array([x_o, y_o, 0.0, 0.0], dtype=float)
        self._P = np.diag([sigma_m**2, sigma_m**2, 0.5**2, 0.5**2])
        self._initialized = True

    def _kf_predict(self, dt: float) -> None:
        if not self._initialized or dt <= 0.0:
            return
        F = np.array([
            [1.0, 0.0, dt,  0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)
        # Gentle velocity damping during prediction prevents runaway coasting
        F[2, 2] = max(0.7, 1.0 - 0.35 * dt)
        F[3, 3] = max(0.7, 1.0 - 0.35 * dt)

        q = self.process_noise_accel**2
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        Q = q * np.array([
            [0.25 * dt4, 0.0,        0.5 * dt3, 0.0],
            [0.0,        0.25 * dt4, 0.0,       0.5 * dt3],
            [0.5 * dt3,  0.0,        dt2,       0.0],
            [0.0,        0.5 * dt3,  0.0,       dt2],
        ], dtype=float)

        self._x = F @ self._x
        # Clamp unrealistic velocities
        spd = math.hypot(self._x[2], self._x[3])
        if spd > self.max_person_speed_mps:
            scale = self.max_person_speed_mps / spd
            self._x[2] *= scale
            self._x[3] *= scale
        self._P = F @ self._P @ F.T + Q

    def _kf_update(self, x_meas: float, y_meas: float, sigma_m: float) -> None:
        H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ], dtype=float)
        z = np.array([x_meas, y_meas], dtype=float)
        R = np.eye(2, dtype=float) * (sigma_m**2)
        y = z - H @ self._x
        S = H @ self._P @ H.T + R
        K = self._P @ H.T @ np.linalg.inv(S)
        self._x = self._x + K @ y
        I_KH = np.eye(4) - K @ H
        self._P = I_KH @ self._P @ I_KH.T + K @ R @ K.T

    # ------- main update step -------

    def step(
        self,
        now: float,
        detections: list[Detection2D],
        odom: OdomPose,
        gimbal_yaw_rad: float,
        *,
        depth_image_m: Optional[np.ndarray] = None,
        scan: Optional[LaserScanData] = None,
    ) -> TargetEstimate:
        """Advance tracker by one cycle and return fused target estimate."""
        if self._state == FollowState.IDLE:
            return TargetEstimate(state=FollowState.IDLE)

        dt = 0.0 if self._last_update_t is None else max(0.0, min(0.5, now - self._last_update_t))
        self._last_update_t = now
        self._kf_predict(dt)

        pred_bearing, pred_dist = (0.0, None)
        if self._initialized:
            pred_bearing, pred_dist = self.odom_to_base_polar(self._x[0], self._x[1], odom)

        # Evaluate every candidate detection in odom coordinates
        evaluated = []
        for det in detections:
            bearing = self.detection_bearing_base(det, gimbal_yaw_rad)
            rng = self.range_fusion.estimate(
                bearing,
                det,
                depth_image_m=depth_image_m,
                scan=scan,
                predicted_range_m=pred_dist if self._initialized else None,
            )
            xo, yo = self.base_to_odom(bearing, rng.distance_m, odom)
            evaluated.append((det, bearing, rng, xo, yo))

        matched = self._associate(evaluated, pred_bearing)

        if matched is not None:
            det, bearing, rng, xo, yo = matched
            if not self._initialized:
                self._kf_init(xo, yo, rng.sigma_m)
            else:
                self._kf_update(xo, yo, rng.sigma_m)

            self._last_seen_t = now
            self._last_range_source = rng.source
            if abs(bearing) > math.radians(5.0):
                self._last_bearing_sign = 1.0 if bearing >= 0.0 else -1.0

            # Update appearance EMA only when single clean detection (avoids polluting
            # template during multi-person overlap).
            if det.appearance is not None:
                if self._appearance is None:
                    self._appearance = det.appearance.astype(float).copy()
                elif len(detections) == 1 and det.score >= 0.55:
                    a = self.appearance_ema_alpha
                    self._appearance = (1.0 - a) * self._appearance + a * det.appearance
                    norm = float(np.sum(self._appearance))
                    if norm > 1e-9:
                        self._appearance /= norm

            if self._state == FollowState.ACQUIRING:
                self._acquire_streak += 1
                if self._acquire_streak >= self.acquire_frames:
                    self._state = FollowState.TRACKING
            else:
                self._state = FollowState.TRACKING

            est_bearing, est_dist = self.odom_to_base_polar(self._x[0], self._x[1], odom)
            return TargetEstimate(
                state=self._state,
                x_odom=float(self._x[0]),
                y_odom=float(self._x[1]),
                vx_odom=float(self._x[2]),
                vy_odom=float(self._x[3]),
                bearing_base_rad=est_bearing,
                distance_m=est_dist,
                range_source=self._last_range_source,
                matched_detection=det,
                time_since_seen=0.0,
                last_bearing_sign=self._last_bearing_sign,
            )

        # ---- No visual match this cycle ----
        if not self._initialized:
            self._acquire_streak = 0
            return TargetEstimate(state=self._state, last_bearing_sign=self._last_bearing_sign)

        elapsed = now - self._last_seen_t

        # Brief occlusion backup: check if lidar still tracks legs near KF prediction
        if elapsed <= self.coast_timeout_s and scan is not None:
            est_bearing, est_dist = self.odom_to_base_polar(self._x[0], self._x[1], odom)
            d_lidar = self.range_fusion._from_lidar(est_bearing, scan, est_dist)
            if d_lidar is not None and abs(d_lidar - est_dist) < 0.45:
                xo, yo = self.base_to_odom(est_bearing, d_lidar, odom)
                self._kf_update(xo, yo, self.range_fusion.sigma_lidar_m * 1.5)

        est_bearing, est_dist = self.odom_to_base_polar(self._x[0], self._x[1], odom)

        if self._state == FollowState.ACQUIRING:
            self._acquire_streak = 0
            if elapsed > self.coast_timeout_s:
                self._initialized = False
        elif elapsed <= self.coast_timeout_s:
            self._state = FollowState.COASTING
        elif elapsed <= self.coast_timeout_s + self.search_timeout_s:
            self._state = FollowState.SEARCHING
        else:
            self._state = FollowState.LOST

        return TargetEstimate(
            state=self._state,
            x_odom=float(self._x[0]),
            y_odom=float(self._x[1]),
            vx_odom=float(self._x[2]),
            vy_odom=float(self._x[3]),
            bearing_base_rad=est_bearing,
            distance_m=est_dist,
            range_source=self._last_range_source,
            matched_detection=None,
            time_since_seen=elapsed,
            last_bearing_sign=self._last_bearing_sign,
        )

    def _associate(self, evaluated: list, pred_bearing: float):
        if not evaluated:
            return None

        # Initial acquisition: prefer person centered in front and closest
        if not self._initialized:
            best = None
            best_cost = float('inf')
            for item in evaluated:
                det, bearing, rng, _xo, _yo = item
                cost = 1.2 * abs(bearing) + 0.5 * rng.distance_m - 0.5 * det.score
                if cost < best_cost:
                    best_cost = cost
                    best = item
            return best

        # Locked tracking / re-association: combine odom-space distance + appearance ReID
        best = None
        best_cost = float('inf')
        # Relax spatial gate during active search after occlusion
        dist_gate = self.max_assoc_dist_m * (1.8 if self._state == FollowState.SEARCHING else 1.0)

        for item in evaluated:
            det, bearing, _rng, xo, yo = item
            dist_err = math.hypot(xo - self._x[0], yo - self._x[1])
            ang_err = abs(wrap_pi(bearing - pred_bearing))
            sim = bhattacharyya_similarity(self._appearance, det.appearance)

            # Reject passersby wearing clearly different clothing when appearance is known
            if self._appearance is not None and det.appearance is not None and sim < self.min_appearance_sim:
                continue
            if dist_err > dist_gate and (self._state != FollowState.SEARCHING or sim < 0.72):
                continue

            # Weighted joint association cost (lower is better)
            cost = dist_err + 0.45 * ang_err + 1.8 * (1.0 - sim)
            if cost < best_cost:
                best_cost = cost
                best = item
        return best
