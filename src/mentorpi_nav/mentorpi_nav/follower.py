"""20 Hz holonomic mecanum carrot / pure-pursuit path follower."""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .planner import Pose2D, normalize_angle


DEFAULT_MAX_LINEAR_VEL = 0.26     # m/s
DEFAULT_MAX_ANGULAR_VEL = 0.90    # rad/s
DEFAULT_MIN_LINEAR_VEL = 0.07     # m/s (overcomes mecanum static friction near goal)
DEFAULT_MIN_ANGULAR_VEL = 0.14    # rad/s (finishes in-place goal yaw cleanly)
DEFAULT_ACCEL_LIMIT_LINEAR = 0.80  # m/s^2
DEFAULT_ACCEL_LIMIT_ANGULAR = 2.50  # rad/s^2
DEFAULT_LOOKAHEAD_DIST = 0.35     # m
DEFAULT_XY_GOAL_TOLERANCE = 0.12  # m
DEFAULT_YAW_GOAL_TOLERANCE = 0.12  # rad
DEFAULT_KP_LINEAR = 0.95
DEFAULT_KP_YAW = 1.60


@dataclass(frozen=True)
class FollowerCommand:
    """Single-tick output from :class:`HolonomicPathFollower`."""

    vx: float
    vy: float
    wz: float
    arrived: bool
    distance_remaining_m: float
    eta_s: float
    carrot: Pose2D | None = None


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class HolonomicPathFollower:
    """Pure-pursuit / carrot path follower tailored for a holonomic mecanum chassis."""

    def __init__(
        self,
        *,
        max_linear_vel: float = DEFAULT_MAX_LINEAR_VEL,
        max_angular_vel: float = DEFAULT_MAX_ANGULAR_VEL,
        min_linear_vel: float = DEFAULT_MIN_LINEAR_VEL,
        min_angular_vel: float = DEFAULT_MIN_ANGULAR_VEL,
        accel_limit_linear: float = DEFAULT_ACCEL_LIMIT_LINEAR,
        accel_limit_angular: float = DEFAULT_ACCEL_LIMIT_ANGULAR,
        lookahead_dist: float = DEFAULT_LOOKAHEAD_DIST,
        xy_goal_tolerance: float = DEFAULT_XY_GOAL_TOLERANCE,
        yaw_goal_tolerance: float = DEFAULT_YAW_GOAL_TOLERANCE,
        kp_linear: float = DEFAULT_KP_LINEAR,
        kp_yaw: float = DEFAULT_KP_YAW,
    ) -> None:
        self.max_linear_vel = float(max_linear_vel)
        self.max_angular_vel = float(max_angular_vel)
        self.min_linear_vel = float(min_linear_vel)
        self.min_angular_vel = float(min_angular_vel)
        self.accel_limit_linear = float(accel_limit_linear)
        self.accel_limit_angular = float(accel_limit_angular)
        self.lookahead_dist = float(lookahead_dist)
        self.xy_goal_tolerance = float(xy_goal_tolerance)
        self.yaw_goal_tolerance = float(yaw_goal_tolerance)
        self.kp_linear = float(kp_linear)
        self.kp_yaw = float(kp_yaw)

        self._path: list[Pose2D] = []
        self._seg_lengths: list[float] = []
        self._progress_idx: int = 0
        self._rotating_to_goal: bool = False
        self._prev_vx: float = 0.0
        self._prev_vy: float = 0.0
        self._prev_wz: float = 0.0

    def set_path(self, path: Sequence[Pose2D]) -> None:
        self._path = list(path)
        self._seg_lengths = [
            math.hypot(
                self._path[i + 1].x - self._path[i].x,
                self._path[i + 1].y - self._path[i].y,
            )
            for i in range(max(0, len(self._path) - 1))
        ]
        self._progress_idx = 0
        self._rotating_to_goal = False

    def reset_velocity(self) -> None:
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self._prev_wz = 0.0

    def reset(self) -> None:
        self._path = []
        self._seg_lengths = []
        self._progress_idx = 0
        self._rotating_to_goal = False
        self.reset_velocity()

    def _project_onto_path(self, pose: Pose2D) -> tuple[int, float, float, float, float]:
        """Return ``(seg_idx, frac, proj_x, proj_y, remaining_dist_m)``."""
        n = len(self._path)
        if n <= 1:
            p = self._path[0]
            return 0, 0.0, p.x, p.y, math.hypot(p.x - pose.x, p.y - pose.y)

        # Search locally ahead of previous progress first; fall back globally if far off path.
        search_end = min(n - 1, self._progress_idx + 12)
        best = self._best_projection_in_range(pose, self._progress_idx, search_end)
        if best[4] > 0.60:
            best = self._best_projection_in_range(pose, 0, n - 1)

        seg_idx, frac, proj_x, proj_y, _ = best
        self._progress_idx = seg_idx

        rem = self._seg_lengths[seg_idx] * (1.0 - frac)
        for j in range(seg_idx + 1, n - 1):
            rem += self._seg_lengths[j]
        return seg_idx, frac, proj_x, proj_y, rem

    def _best_projection_in_range(
        self,
        pose: Pose2D,
        start_seg: int,
        end_seg: int,
    ) -> tuple[int, float, float, float, float]:
        best_seg = start_seg
        best_frac = 0.0
        best_px = self._path[start_seg].x
        best_py = self._path[start_seg].y
        best_d2 = float('inf')

        for i in range(start_seg, end_seg):
            p0 = self._path[i]
            p1 = self._path[i + 1]
            dx = p1.x - p0.x
            dy = p1.y - p0.y
            len_sq = dx * dx + dy * dy
            if len_sq < 1e-12:
                frac = 0.0
                px, py = p0.x, p0.y
            else:
                frac = _clamp(((pose.x - p0.x) * dx + (pose.y - p0.y) * dy) / len_sq, 0.0, 1.0)
                px = p0.x + dx * frac
                py = p0.y + dy * frac
            d2 = (pose.x - px) ** 2 + (pose.y - py) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_seg = i
                best_frac = frac
                best_px = px
                best_py = py

        return best_seg, best_frac, best_px, best_py, math.sqrt(best_d2)

    def _carrot_point(self, seg_idx: int, frac: float, proj_x: float, proj_y: float) -> Pose2D:
        if len(self._path) == 1:
            return self._path[0]

        remaining_la = self.lookahead_dist
        cur_x, cur_y = proj_x, proj_y
        p_next = self._path[seg_idx + 1]
        seg_rem = self._seg_lengths[seg_idx] * (1.0 - frac)
        if seg_rem >= remaining_la and seg_rem > 1e-6:
            t = remaining_la / seg_rem
            return Pose2D(
                cur_x + (p_next.x - cur_x) * t,
                cur_y + (p_next.y - cur_y) * t,
                p_next.yaw,
            )

        remaining_la -= seg_rem
        for j in range(seg_idx + 1, len(self._path) - 1):
            seg_len = self._seg_lengths[j]
            if seg_len >= remaining_la and seg_len > 1e-6:
                p0 = self._path[j]
                p1 = self._path[j + 1]
                t = remaining_la / seg_len
                return Pose2D(
                    p0.x + (p1.x - p0.x) * t,
                    p0.y + (p1.y - p0.y) * t,
                    p1.yaw,
                )
            remaining_la -= seg_len

        return self._path[-1]

    def _apply_accel_ramp(
        self,
        des_vx: float,
        des_vy: float,
        des_wz: float,
        dt: float,
    ) -> tuple[float, float, float]:
        dvx = des_vx - self._prev_vx
        dvy = des_vy - self._prev_vy
        dv = math.hypot(dvx, dvy)
        max_dv = self.accel_limit_linear * dt
        if dv > max_dv and dv > 1e-9:
            scale = max_dv / dv
            vx = self._prev_vx + dvx * scale
            vy = self._prev_vy + dvy * scale
        else:
            vx = des_vx
            vy = des_vy

        dwz = des_wz - self._prev_wz
        max_dw = self.accel_limit_angular * dt
        if abs(dwz) > max_dw:
            wz = self._prev_wz + math.copysign(max_dw, dwz)
        else:
            wz = des_wz

        self._prev_vx = vx
        self._prev_vy = vy
        self._prev_wz = wz
        return vx, vy, wz

    def compute(self, pose: Pose2D, dt: float) -> FollowerCommand:
        """Compute one ``(vx, vy, wz)`` body-frame command for ``pose`` in ``map`` frame."""
        if not self._path:
            self.reset_velocity()
            return FollowerCommand(0.0, 0.0, 0.0, True, 0.0, 0.0, None)

        dt_clamped = _clamp(float(dt), 0.01, 0.25)
        goal = self._path[-1]
        goal_dist = math.hypot(goal.x - pose.x, goal.y - pose.y)
        yaw_err_goal = normalize_angle(goal.yaw - pose.yaw)

        seg_idx, frac, proj_x, proj_y, path_rem = self._project_onto_path(pose)
        dist_remaining = max(path_rem, goal_dist) if goal_dist < self.xy_goal_tolerance else path_rem
        # Guard against projection slightly shorter than straight line to goal.
        dist_remaining = max(dist_remaining, goal_dist)

        # Hysteresis around final in-place rotation phase.
        if goal_dist <= self.xy_goal_tolerance:
            self._rotating_to_goal = True
        elif goal_dist > self.xy_goal_tolerance * 1.6:
            self._rotating_to_goal = False

        if self._rotating_to_goal:
            if abs(yaw_err_goal) <= self.yaw_goal_tolerance:
                self.reset_velocity()
                return FollowerCommand(
                    vx=0.0,
                    vy=0.0,
                    wz=0.0,
                    arrived=True,
                    distance_remaining_m=round(goal_dist, 3),
                    eta_s=0.0,
                    carrot=goal,
                )

            raw_wz = _clamp(
                self.kp_yaw * yaw_err_goal,
                -self.max_angular_vel,
                self.max_angular_vel,
            )
            if abs(raw_wz) < self.min_angular_vel:
                raw_wz = math.copysign(self.min_angular_vel, yaw_err_goal)

            vx, vy, wz = self._apply_accel_ramp(0.0, 0.0, raw_wz, dt_clamped)
            turn_rate = max(abs(wz), self.min_angular_vel, 0.15)
            eta_s = round(abs(yaw_err_goal) / turn_rate, 1)
            return FollowerCommand(
                vx=vx,
                vy=vy,
                wz=wz,
                arrived=False,
                distance_remaining_m=round(goal_dist, 3),
                eta_s=eta_s,
                carrot=goal,
            )

        carrot = self._carrot_point(seg_idx, frac, proj_x, proj_y)
        dx_m = carrot.x - pose.x
        dy_m = carrot.y - pose.y
        d_carrot = math.hypot(dx_m, dy_m)

        # Transform carrot displacement into base_link body frame (+x forward, +y left).
        cos_y = math.cos(pose.yaw)
        sin_y = math.sin(pose.yaw)
        ex_b = cos_y * dx_m + sin_y * dy_m
        ey_b = -sin_y * dx_m + cos_y * dy_m

        # Align heading smoothly along travel vector while cruising, blending to goal yaw close in.
        travel_yaw = math.atan2(dy_m, dx_m) if d_carrot > 1e-4 else goal.yaw
        blend_dist = self.lookahead_dist * 0.85
        if goal_dist < blend_dist:
            alpha = _clamp(1.0 - (goal_dist / max(blend_dist, 1e-4)), 0.0, 1.0)
            target_yaw = normalize_angle(
                travel_yaw + alpha * normalize_angle(goal.yaw - travel_yaw)
            )
        else:
            target_yaw = travel_yaw

        heading_err = normalize_angle(target_yaw - pose.yaw)
        des_wz = _clamp(
            self.kp_yaw * heading_err,
            -self.max_angular_vel,
            self.max_angular_vel,
        )

        # Speed profile: ramp down near goal + gently slow on sharp heading changes.
        v_mag = min(self.max_linear_vel, max(self.min_linear_vel, self.kp_linear * dist_remaining))
        turn_scale = max(0.45, math.cos(min(abs(heading_err), math.pi / 2.0)))
        v_mag = max(self.min_linear_vel, v_mag * turn_scale)

        if d_carrot > 1e-5:
            des_vx = (ex_b / d_carrot) * v_mag
            des_vy = (ey_b / d_carrot) * v_mag
        else:
            des_vx, des_vy = 0.0, 0.0

        vx, vy, wz = self._apply_accel_ramp(des_vx, des_vy, des_wz, dt_clamped)

        cruise_speed = max(0.75 * self.max_linear_vel, 0.10)
        eta_lin = dist_remaining / cruise_speed
        eta_rot = abs(yaw_err_goal) / max(0.65 * self.max_angular_vel, 0.25)
        eta_s = round(eta_lin + 0.35 * eta_rot, 1)

        return FollowerCommand(
            vx=vx,
            vy=vy,
            wz=wz,
            arrived=False,
            distance_remaining_m=round(dist_remaining, 3),
            eta_s=eta_s,
            carrot=carrot,
        )
