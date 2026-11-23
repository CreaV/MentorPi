"""Three-tier range estimation for dual-camera + 360° lidar coexistence.

Priority order for a person at bearing `bearing_base_rad` (in base_link):
  Tier 1 — Gemini 2 Depth (when |bearing| < depth_fov_half_rad and depth fresh):
           Robust 30th-percentile depth inside the projected angular column band.
           Avoids background walls while rejecting isolated speckle noise.
  Tier 2 — MS200 360° Lidar /scan (works at ALL gimbal angles, ±180°):
           Extracts contiguous angular clusters within [bearing - Δ, bearing + Δ],
           rejects wide planar walls (cluster width > max_leg_cluster_width),
           and selects the cluster closest to the Kalman-predicted range (or nearest
           plausible cluster when initializing).
  Tier 3 — Monocular bbox apparent height fallback:
           d ≈ (H_nominal * fy_mono) / bbox_height_px. Higher sigma_m so the
           Kalman filter weights it lightly and the controller caps forward speed.
"""
from __future__ import annotations

import math
from typing import Optional
import numpy as np

from .types import Detection2D, LaserScanData, RangeMeasurement


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class RangeFusion:
    def __init__(
        self,
        *,
        min_range_m: float = 0.35,
        max_range_m: float = 4.5,
        # Tier 1: Gemini 2 depth (calibrated fx=518.6 @ 640px -> half HFOV ~31.7°)
        depth_fx: float = 518.6,
        depth_cx: float = 317.2,
        depth_max_bearing_rad: float = math.radians(26.0),
        depth_offset_x_m: float = 0.1017,
        depth_band_half_px: int = 24,
        # Tier 2: MS200 lidar leg clustering
        lidar_offset_x_m: float = -0.012242,
        lidar_sector_half_rad: float = math.radians(10.0),
        lidar_ignore_radius_m: float = 0.22,
        lidar_cluster_jump_m: float = 0.18,
        lidar_max_cluster_width_m: float = 0.75,
        # Tier 3: Monocular fallback
        mono_fy_px: float = 520.0,
        nominal_person_height_m: float = 1.65,
        # Measurement standard deviations (meters)
        sigma_depth_m: float = 0.10,
        sigma_lidar_m: float = 0.14,
        sigma_mono_m: float = 0.55,
    ):
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.depth_fx = depth_fx
        self.depth_cx = depth_cx
        self.depth_max_bearing_rad = depth_max_bearing_rad
        self.depth_offset_x_m = depth_offset_x_m
        self.depth_band_half_px = depth_band_half_px
        self.lidar_offset_x_m = lidar_offset_x_m
        self.lidar_sector_half_rad = lidar_sector_half_rad
        self.lidar_ignore_radius_m = lidar_ignore_radius_m
        self.lidar_cluster_jump_m = lidar_cluster_jump_m
        self.lidar_max_cluster_width_m = lidar_max_cluster_width_m
        self.mono_fy_px = mono_fy_px
        self.nominal_person_height_m = nominal_person_height_m
        self.sigma_depth_m = sigma_depth_m
        self.sigma_lidar_m = sigma_lidar_m
        self.sigma_mono_m = sigma_mono_m

    def estimate(
        self,
        bearing_base_rad: float,
        detection: Detection2D,
        *,
        depth_image_m: Optional[np.ndarray] = None,
        scan: Optional[LaserScanData] = None,
        predicted_range_m: Optional[float] = None,
    ) -> RangeMeasurement:
        """Compute best available target range in base_link frame."""
        # Tier 1: Gemini 2 depth when person is inside forward stereo cone
        if depth_image_m is not None and abs(bearing_base_rad) <= self.depth_max_bearing_rad:
            d_depth = self._from_depth(bearing_base_rad, depth_image_m)
            if d_depth is not None:
                return RangeMeasurement(
                    distance_m=d_depth,
                    source='depth',
                    sigma_m=self.sigma_depth_m,
                )

        # Tier 2: MS200 360° lidar angular sector leg clustering
        if scan is not None:
            d_lidar = self._from_lidar(bearing_base_rad, scan, predicted_range_m)
            if d_lidar is not None:
                return RangeMeasurement(
                    distance_m=d_lidar,
                    source='lidar',
                    sigma_m=self.sigma_lidar_m,
                )

        # Tier 3: Monocular apparent bbox height fallback
        d_mono = self._from_mono_bbox(detection)
        return RangeMeasurement(
            distance_m=d_mono,
            source='mono_bbox',
            sigma_m=self.sigma_mono_m,
        )

    def _from_depth(self, bearing_base_rad: float, depth_m: np.ndarray) -> Optional[float]:
        if depth_m.ndim != 2 or depth_m.size == 0:
            return None
        h, w = depth_m.shape
        # REP-103: bearing > 0 is left -> smaller image column u
        u_center = int(round(self.depth_cx - self.depth_fx * math.tan(bearing_base_rad)))
        u0 = max(0, u_center - self.depth_band_half_px)
        u1 = min(w, u_center + self.depth_band_half_px)
        if u1 - u0 < 4:
            return None
        # Sample upper-middle vertical band (avoids floor hits at bottom & ceiling at top)
        v0 = int(0.15 * h)
        v1 = int(0.75 * h)
        roi = depth_m[v0:v1, u0:u1]
        valid = roi[np.isfinite(roi) & (roi >= self.min_range_m) & (roi <= self.max_range_m)]
        if valid.size < 25:
            return None
        # 30th percentile favors foreground person over background wall behind shoulders
        z_cam = float(np.percentile(valid, 30))
        d_base = z_cam / max(0.5, math.cos(bearing_base_rad)) + self.depth_offset_x_m * math.cos(bearing_base_rad)
        return float(np.clip(d_base, self.min_range_m, self.max_range_m))

    def _from_lidar(
        self,
        bearing_base_rad: float,
        scan: LaserScanData,
        predicted_range_m: Optional[float],
    ) -> Optional[float]:
        ranges = scan.ranges
        n = len(ranges)
        if n == 0 or scan.angle_increment == 0.0:
            return None

        lo_r = max(scan.range_min, self.lidar_ignore_radius_m, self.min_range_m)
        hi_r = min(scan.range_max, self.max_range_m)

        # Collect valid (angle, range) hits inside the target angular window
        pts: list[tuple[float, float]] = []
        for idx in range(n):
            r = float(ranges[idx])
            if not math.isfinite(r) or r < lo_r or r > hi_r:
                continue
            ang = wrap_pi(scan.angle_min + idx * scan.angle_increment)
            if abs(wrap_pi(ang - bearing_base_rad)) <= self.lidar_sector_half_rad:
                pts.append((ang, r))

        if not pts:
            return None

        # Sort by angular offset around target bearing to cluster cleanly across +/-pi wrap
        pts.sort(key=lambda item: wrap_pi(item[0] - bearing_base_rad))

        # Segment contiguous range jumps into physical clusters
        clusters: list[list[tuple[float, float]]] = [[pts[0]]]
        for ang, r in pts[1:]:
            prev_ang, prev_r = clusters[-1][-1]
            # Euclidean distance between consecutive scan points
            d_ang = wrap_pi(ang - prev_ang)
            gap = math.hypot(r - prev_r, 0.5 * (r + prev_r) * d_ang)
            if gap <= self.lidar_cluster_jump_m:
                clusters[-1].append((ang, r))
            else:
                clusters.append([(ang, r)])

        # Score candidate clusters: reject wide walls (> max_cluster_width), prefer
        # proximity to predicted_range_m (or nearest plausible cluster on init).
        candidates: list[tuple[float, float]] = []  # (score, base_range)
        for cl in clusters:
            xs = [r * math.cos(a) for a, r in cl]
            ys = [r * math.sin(a) for a, r in cl]
            chord_width = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
            if chord_width > self.lidar_max_cluster_width_m:
                continue  # likely a flat wall segment, not legs
            r_med = float(np.median([r for _, r in cl]))
            # Convert from laser_frame to base_link approximate radial distance
            ang_med = float(np.median([wrap_pi(a - bearing_base_rad) for a, _ in cl])) + bearing_base_rad
            bx = r_med * math.cos(ang_med) + self.lidar_offset_x_m
            by = r_med * math.sin(ang_med)
            d_base = math.hypot(bx, by)
            if not (self.min_range_m <= d_base <= self.max_range_m):
                continue

            if predicted_range_m is not None:
                # Gate out sudden background wall jumps > 1.2 m away from prediction
                err = abs(d_base - predicted_range_m)
                if err > 1.2:
                    continue
                score = err + 0.15 * abs(wrap_pi(ang_med - bearing_base_rad))
            else:
                score = d_base + 0.3 * abs(wrap_pi(ang_med - bearing_base_rad))
            candidates.append((score, d_base))

        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        return candidates[0][1]

    def _from_mono_bbox(self, det: Detection2D) -> float:
        # Note: when close, only upper body / torso may be visible; clamp safely
        d = (self.nominal_person_height_m * self.mono_fy_px) / max(20.0, det.height)
        return float(np.clip(d, self.min_range_m, self.max_range_m))
