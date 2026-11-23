"""Decoupled dual-loop active-vision controller for MentorPi person following.

Loop 1 — Gimbal Visual Servo (inner fast loop):
  - Centers the locked person in the monocular frame via deadbanded incremental
    PD control on yaw/pitch.
  - Applies chassis-yaw feedforward (-wz * dt) so rotating the mecanum base does
    not make the gimbal lag or overshoot.
  - Enforces soft angle limits so servo horns and the USB cable never bind.
  - Drives an active pan sweep during SEARCHING toward the target's last-known
    direction, expanding recovery FOV to ~240° without spinning the whole base.

Loop 2 — Mecanum Chassis Follower (outer smooth loop):
  - Aligns chassis heading (base_link +X and Gemini 2) with target bearing
    `bearing_base_rad`, naturally pulling the gimbal back toward center (90°).
  - Regulates standoff distance `target_distance_m` with deadband and cosine
    alignment gating (turns toward the person before advancing).
  - Optional gentle retreat if the person steps too close.
  - Optional reactive lateral sidestep (`vy`) using `/scan` to slip past chair
    legs / doorframes while `base_node`'s `obstacle_guard` remains the hard stop.
"""
from __future__ import annotations

import math
from typing import Optional
import numpy as np

from .range_fusion import wrap_pi
from .types import (
    ChassisCommand,
    FollowState,
    GimbalCommand,
    LaserScanData,
    TargetEstimate,
)


class DualLoopFollowController:
    def __init__(
        self,
        *,
        # Gimbal calibration & limits (degrees, matching /gimbal/cmd 0..180)
        gimbal_yaw_center_deg: float = 90.0,
        gimbal_pitch_center_deg: float = 90.0,
        gimbal_yaw_sign: float = -1.0,    # sign linking servo deg delta -> REP-103 +yaw (CCW)
        gimbal_pitch_sign: float = -1.0,  # sign linking servo deg delta -> REP-103 +pitch (down)
        gimbal_yaw_min_deg: float = 15.0,
        gimbal_yaw_max_deg: float = 165.0,
        gimbal_pitch_min_deg: float = 55.0,
        gimbal_pitch_max_deg: float = 135.0,
        # Gimbal visual servo tuning
        gimbal_kp_yaw_deg: float = 16.0,    # deg step per unit norm_ex at nominal dt
        gimbal_kp_pitch_deg: float = 12.0,
        gimbal_deadband_x: float = 0.07,
        gimbal_deadband_y: float = 0.09,
        gimbal_target_ey: float = -0.10,    # slightly above image center to keep upper torso framed
        gimbal_max_step_deg: float = 8.0,
        gimbal_ff_gain: float = 0.85,       # chassis wz feedforward cancellation
        search_pan_speed_dps: float = 45.0,
        search_pan_limit_deg: float = 70.0,
        # Chassis follower tuning (conservative MentorPi indoor limits)
        target_distance_m: float = 1.05,
        distance_deadband_m: float = 0.15,
        retreat_distance_m: float = 0.60,
        allow_retreat: bool = True,
        kp_linear: float = 0.55,
        kp_angular: float = 1.25,
        strafe_gain: float = 0.0,
        max_linear_vel: float = 0.35,
        max_retreat_vel: float = 0.18,
        max_strafe_vel: float = 0.22,
        max_angular_vel: float = 1.1,
        angular_deadband_rad: float = math.radians(6.0),
        align_gate_rad: float = math.radians(65.0),
        mono_fallback_speed_cap: float = 0.18,
        # Reactive lateral obstacle avoidance (soft bias; base_node guard is hard stop)
        enable_reactive_sidestep: bool = True,
        sidestep_trigger_m: float = 0.65,
        sidestep_gain: float = 0.35,
    ):
        self.gimbal_yaw_center_deg = gimbal_yaw_center_deg
        self.gimbal_pitch_center_deg = gimbal_pitch_center_deg
        self.gimbal_yaw_sign = gimbal_yaw_sign
        self.gimbal_pitch_sign = gimbal_pitch_sign
        self.gimbal_yaw_min_deg = gimbal_yaw_min_deg
        self.gimbal_yaw_max_deg = gimbal_yaw_max_deg
        self.gimbal_pitch_min_deg = gimbal_pitch_min_deg
        self.gimbal_pitch_max_deg = gimbal_pitch_max_deg

        self.gimbal_kp_yaw_deg = gimbal_kp_yaw_deg
        self.gimbal_kp_pitch_deg = gimbal_kp_pitch_deg
        self.gimbal_deadband_x = gimbal_deadband_x
        self.gimbal_deadband_y = gimbal_deadband_y
        self.gimbal_target_ey = gimbal_target_ey
        self.gimbal_max_step_deg = gimbal_max_step_deg
        self.gimbal_ff_gain = gimbal_ff_gain
        self.search_pan_speed_dps = search_pan_speed_dps
        self.search_pan_limit_deg = search_pan_limit_deg

        self.target_distance_m = target_distance_m
        self.distance_deadband_m = distance_deadband_m
        self.retreat_distance_m = retreat_distance_m
        self.allow_retreat = allow_retreat
        self.kp_linear = kp_linear
        self.kp_angular = kp_angular
        self.strafe_gain = strafe_gain
        self.max_linear_vel = max_linear_vel
        self.max_retreat_vel = max_retreat_vel
        self.max_strafe_vel = max_strafe_vel
        self.max_angular_vel = max_angular_vel
        self.angular_deadband_rad = angular_deadband_rad
        self.align_gate_rad = align_gate_rad
        self.mono_fallback_speed_cap = mono_fallback_speed_cap

        self.enable_reactive_sidestep = enable_reactive_sidestep
        self.sidestep_trigger_m = sidestep_trigger_m
        self.sidestep_gain = sidestep_gain

        self._cmd_yaw_deg = gimbal_yaw_center_deg
        self._cmd_pitch_deg = gimbal_pitch_center_deg
        self._search_dir = 1.0  # in REP-103 yaw (+1 left, -1 right)

    @property
    def current_gimbal(self) -> GimbalCommand:
        return GimbalCommand(yaw_deg=self._cmd_yaw_deg, pitch_deg=self._cmd_pitch_deg)

    def reset(self) -> GimbalCommand:
        self._cmd_yaw_deg = self.gimbal_yaw_center_deg
        self._cmd_pitch_deg = self.gimbal_pitch_center_deg
        self._search_dir = 1.0
        return self.current_gimbal

    def _clamp_gimbal(self, yaw_deg: float, pitch_deg: float) -> GimbalCommand:
        y = max(self.gimbal_yaw_min_deg, min(self.gimbal_yaw_max_deg, yaw_deg))
        p = max(self.gimbal_pitch_min_deg, min(self.gimbal_pitch_max_deg, pitch_deg))
        self._cmd_yaw_deg = y
        self._cmd_pitch_deg = p
        return GimbalCommand(yaw_deg=y, pitch_deg=p)

    def compute(
        self,
        estimate: TargetEstimate,
        dt: float,
        *,
        robot_wz_rad: float = 0.0,
        scan: Optional[LaserScanData] = None,
    ) -> tuple[GimbalCommand, ChassisCommand]:
        """Compute synchronized gimbal and chassis commands for one control tick."""
        dt = max(0.005, min(0.25, dt))

        if estimate.state in (FollowState.IDLE, FollowState.LOST):
            # Safe stop; smoothly return gimbal toward center
            g = self._slew_gimbal_toward(
                self.gimbal_yaw_center_deg, self.gimbal_pitch_center_deg, dt, rate_dps=60.0)
            return g, ChassisCommand(0.0, 0.0, 0.0, notes=(estimate.state.value,))

        if estimate.state == FollowState.ACQUIRING:
            # Hold base still while locking onto candidate; track visually if seen
            if estimate.matched_detection is not None:
                g = self._visual_servo(estimate, dt, robot_wz_rad=0.0)
            else:
                g = self._slew_gimbal_toward(
                    self.gimbal_yaw_center_deg, self.gimbal_pitch_center_deg, dt, rate_dps=45.0)
            return g, ChassisCommand(0.0, 0.0, 0.0, notes=('acquiring',))

        if estimate.state == FollowState.SEARCHING:
            # Stop forward travel; pan gimbal actively toward last-seen bearing
            g = self._search_sweep(estimate, dt)
            # Slow chassis turn toward last-seen side to assist wide recovery
            wz = max(-0.45, min(0.45, 0.35 * estimate.last_bearing_sign))
            return g, ChassisCommand(0.0, 0.0, wz, notes=('searching',))

        # ---- TRACKING or COASTING ----
        chassis = self._compute_chassis(estimate, scan)

        if estimate.matched_detection is not None:
            gimbal = self._visual_servo(estimate, dt, robot_wz_rad=chassis.wz if abs(robot_wz_rad) < 1e-3 else robot_wz_rad)
        else:
            # COASTING: aim gimbal directly at Kalman-predicted bearing in base_link
            target_yaw_deg = self.gimbal_yaw_center_deg + (
                math.degrees(estimate.bearing_base_rad) / self.gimbal_yaw_sign
            )
            gimbal = self._slew_gimbal_toward(
                target_yaw_deg, self._cmd_pitch_deg, dt, rate_dps=90.0)

        return gimbal, chassis

    def _visual_servo(
        self, estimate: TargetEstimate, dt: float, *, robot_wz_rad: float
    ) -> GimbalCommand:
        det = estimate.matched_detection
        assert det is not None

        # Image error: ex > 0 means person is to the RIGHT of center -> need negative REP-103 yaw
        ex = det.norm_ex
        ey = det.norm_ey - self.gimbal_target_ey  # ey > 0 means person is BELOW target -> pitch down (+REP-103)

        if abs(ex) < self.gimbal_deadband_x:
            ex = 0.0
        if abs(ey) < self.gimbal_deadband_y:
            ey = 0.0

        # Scale gain gently by dt relative to 20Hz nominal loop (0.05s)
        dt_scale = min(1.5, dt / 0.05)

        # Desired REP-103 angular corrections (degrees)
        d_yaw_rep_deg = -self.gimbal_kp_yaw_deg * ex * dt_scale
        # Feedforward: if robot turns CCW (+wz), counter-rotate gimbal CW (-wz*dt)
        d_yaw_rep_deg -= self.gimbal_ff_gain * math.degrees(robot_wz_rad * dt)

        d_pitch_rep_deg = self.gimbal_kp_pitch_deg * ey * dt_scale

        # Map REP-103 deltas to servo degrees and apply slew limit
        d_yaw_srv = max(
            -self.gimbal_max_step_deg,
            min(self.gimbal_max_step_deg, d_yaw_rep_deg / self.gimbal_yaw_sign),
        )
        d_pitch_srv = max(
            -self.gimbal_max_step_deg,
            min(self.gimbal_max_step_deg, d_pitch_rep_deg / self.gimbal_pitch_sign),
        )
        return self._clamp_gimbal(
            self._cmd_yaw_deg + d_yaw_srv,
            self._cmd_pitch_deg + d_pitch_srv,
        )

    def _search_sweep(self, estimate: TargetEstimate, dt: float) -> GimbalCommand:
        # On entry to search, sweep toward last_bearing_sign first
        if estimate.time_since_seen < 1.6:
            self._search_dir = estimate.last_bearing_sign

        current_rep_yaw = (self._cmd_yaw_deg - self.gimbal_yaw_center_deg) * self.gimbal_yaw_sign
        next_rep_yaw = current_rep_yaw + self._search_dir * self.search_pan_speed_dps * dt
        if next_rep_yaw >= self.search_pan_limit_deg:
            next_rep_yaw = self.search_pan_limit_deg
            self._search_dir = -1.0
        elif next_rep_yaw <= -self.search_pan_limit_deg:
            next_rep_yaw = -self.search_pan_limit_deg
            self._search_dir = 1.0

        yaw_srv = self.gimbal_yaw_center_deg + next_rep_yaw / self.gimbal_yaw_sign
        # Gently return pitch to nominal slightly-upward search angle
        pitch_srv = self._step_toward(self._cmd_pitch_deg, self.gimbal_pitch_center_deg, 40.0 * dt)
        return self._clamp_gimbal(yaw_srv, pitch_srv)

    def _slew_gimbal_toward(
        self, target_yaw_deg: float, target_pitch_deg: float, dt: float, *, rate_dps: float
    ) -> GimbalCommand:
        step = rate_dps * dt
        y = self._step_toward(self._cmd_yaw_deg, target_yaw_deg, step)
        p = self._step_toward(self._cmd_pitch_deg, target_pitch_deg, step)
        return self._clamp_gimbal(y, p)

    @staticmethod
    def _step_toward(current: float, target: float, max_step: float) -> float:
        delta = target - current
        if abs(delta) <= max_step:
            return target
        return current + math.copysign(max_step, delta)

    def _compute_chassis(
        self, estimate: TargetEstimate, scan: Optional[LaserScanData]
    ) -> ChassisCommand:
        bearing = wrap_pi(estimate.bearing_base_rad)
        dist = estimate.distance_m
        notes: list[str] = [estimate.state.value, f'range:{estimate.range_source}']

        # 1. Angular velocity: align base_link +X with target bearing
        if abs(bearing) <= self.angular_deadband_rad:
            wz = 0.0
        else:
            wz = max(-self.max_angular_vel, min(self.max_angular_vel, self.kp_angular * bearing))

        # 2. Linear forward/retreat velocity
        vx = 0.0
        dist_err = dist - self.target_distance_m
        if dist_err > self.distance_deadband_m:
            # Only advance when roughly facing the person; turn first if off-axis
            if abs(bearing) < self.align_gate_rad:
                align_scale = max(0.0, math.cos(bearing))
                speed_cap = self.max_linear_vel
                if estimate.range_source == 'mono_bbox':
                    speed_cap = min(speed_cap, self.mono_fallback_speed_cap)
                if estimate.state == FollowState.COASTING:
                    speed_cap *= 0.5  # slow down carefully during brief occlusion
                vx = min(speed_cap, self.kp_linear * (dist_err - self.distance_deadband_m) * align_scale)
        elif self.allow_retreat and dist < self.retreat_distance_m and abs(bearing) < math.radians(55.0):
            vx = -min(self.max_retreat_vel, self.kp_linear * (self.retreat_distance_m - dist))
            notes.append('retreat')

        # 3. Optional coordinated strafe + reactive obstacle sidestep
        vy = 0.0
        if self.strafe_gain > 0.0 and abs(bearing) > self.angular_deadband_rad and dist > 0.7:
            vy += self.strafe_gain * math.sin(bearing)

        if self.enable_reactive_sidestep and vx > 0.05 and scan is not None:
            bias = self._reactive_sidestep_bias(scan)
            if abs(bias) > 1e-3:
                vy += bias
                notes.append('sidestep')

        vy = max(-self.max_strafe_vel, min(self.max_strafe_vel, vy))
        return ChassisCommand(vx=vx, vy=vy, wz=wz, notes=tuple(notes))

    def _reactive_sidestep_bias(self, scan: LaserScanData) -> float:
        """Gentle lateral repulsion from asymmetric front-left / front-right obstacles."""
        ranges = scan.ranges
        n = len(ranges)
        if n == 0:
            return 0.0
        fl_min = float('inf')
        fr_min = float('inf')
        lo = max(scan.range_min, 0.20)
        hi = min(scan.range_max, self.sidestep_trigger_m)
        for i in range(n):
            r = float(ranges[i])
            if not math.isfinite(r) or r < lo or r > hi:
                continue
            ang = wrap_pi(scan.angle_min + i * scan.angle_increment)
            # Front-left [12°, 55°] pushes right (-vy); front-right [-55°, -12°] pushes left (+vy)
            if math.radians(12.0) <= ang <= math.radians(55.0):
                if r < fl_min:
                    fl_min = r
            elif math.radians(-55.0) <= ang <= math.radians(-12.0):
                if r < fr_min:
                    fr_min = r
        rep_right = max(0.0, (self.sidestep_trigger_m - fl_min) / self.sidestep_trigger_m) if math.isfinite(fl_min) else 0.0
        rep_left = max(0.0, (self.sidestep_trigger_m - fr_min) / self.sidestep_trigger_m) if math.isfinite(fr_min) else 0.0
        return self.sidestep_gain * (rep_left - rep_right)
