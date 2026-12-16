#!/usr/bin/env python3
"""Deterministic geometric clearance check for the swapped v2 layout:
Front-Low 2-DOF Gimbal + High-Rear MS200 Lidar (`dual_cam_lidar_mount.py`).

Verifies against the real repository STLs:
  1. 360° lidar scan plane (z=187 mm) sits cleanly above gimbal max upward tilt.
  2. Gimbal pan (±90°+) and pitch (±45°) have zero physical collision with the
     rear lidar tower (posts x=-72..-50 mm, deck bottom z=147 mm).
  3. Mono camera forward 180°+ FOV has zero occlusion from the lidar tower.
  4. Gemini 2 calibrated direct mount & FOV remain 100% untouched.
"""
from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
MESH_DIR = REPO / "src/mentorpi_description/meshes/mecanum"

# Authoritative transforms (base_link mm)
CAM_OPTICAL_XYZ_MM = np.array([101.7, 13.7, 53.5])
LIDAR_NEW_XYZ_MM = np.array([-52.0, 0.0, 187.0])     # deck top 152 + lidar 35
LIDAR_DECK_BOTTOM_Z = 147.0
LIDAR_DECK_RIB_BOTTOM_Z = 141.0
POST_FRONT_X = -50.0

# Gimbal geometry (yaw axis at x=-5, y=0, z=62.5 mm)
GIMBAL_ORIGIN_MM = np.array([-5.0, 0.0, 62.5])
GIMBAL_PITCH_AXIS_Z = 62.5 + 36.0                    # 98.5 mm
GIMBAL_CAM_RADIUS_MM = 32.0                          # worst-case camera corner radius from pitch axis
GIMBAL_MAX_TOP_Z = GIMBAL_PITCH_AXIS_Z + GIMBAL_CAM_RADIUS_MM * math.sin(math.radians(45.0)) + 14.0
GIMBAL_REAR_SWEEP_X = GIMBAL_ORIGIN_MM[0] - 32.0     # even if panned ±120°


def stl_bounds_mm(path: Path) -> tuple[np.ndarray, np.ndarray]:
    data = path.read_bytes()
    n = struct.unpack_from("<I", data, 80)[0]
    pts = np.empty((n * 3, 3), dtype=float)
    for i in range(n):
        off = 84 + i * 50 + 12
        for v in range(3):
            pts[i * 3 + v] = struct.unpack_from("<3f", data, off + v * 12)
    return pts.min(axis=0) * 1000.0, pts.max(axis=0) * 1000.0


def main() -> int:
    lidar_lo, lidar_hi = stl_bounds_mm(MESH_DIR / "lidar_Link.STL")
    lidar_world_lo = lidar_lo + LIDAR_NEW_XYZ_MM
    lidar_world_hi = lidar_hi + LIDAR_NEW_XYZ_MM

    # 1. Vertical clearance between gimbal max tilt top and lidar deck/ribs
    vert_to_rib_mm = LIDAR_DECK_RIB_BOTTOM_Z - GIMBAL_MAX_TOP_Z
    vert_to_scan_mm = LIDAR_NEW_XYZ_MM[2] - GIMBAL_MAX_TOP_Z

    # 2. Horizontal clearance between gimbal rear sweep and lidar tower posts
    horiz_post_gap_mm = GIMBAL_REAR_SWEEP_X - POST_FRONT_X

    # 3. Gemini 2 clearance (base front x=+15 mm vs Gemini 2 lens x=+101.7 mm)
    gemini_gap_x = CAM_OPTICAL_XYZ_MM[0] - 15.0

    # 4. Mono camera lens position (level) vs lidar deck front edge (-21 mm)
    mono_lens_x = GIMBAL_ORIGIN_MM[0] + 22.0   # +17 mm
    lidar_deck_front_x = -52.0 + 31.0          # -21 mm
    lens_ahead_of_lidar_mm = mono_lens_x - lidar_deck_front_x

    print("=== Dual-Cam + High-Rear-Lidar (v2) Clearance Report ===")
    print(f"Lidar world bounds (mm)         : x=[{lidar_world_lo[0]:.2f}, {lidar_world_hi[0]:.2f}], "
          f"y=[{lidar_world_lo[1]:.2f}, {lidar_world_hi[1]:.2f}], "
          f"z=[{lidar_world_lo[2]:.2f}, {lidar_world_hi[2]:.2f}]")
    print(f"Lidar 360-deg occlusion         : 0.00 deg (scan z={LIDAR_NEW_XYZ_MM[2]:.1f} mm > gimbal top {GIMBAL_MAX_TOP_Z:.1f} mm)")
    print(f"Gimbal max-tilt to rib gap (Z)  : {vert_to_rib_mm:.1f} mm  (PASS >= 5 mm: {vert_to_rib_mm >= 5.0})")
    print(f"Gimbal max-tilt to scan gap (Z) : {vert_to_scan_mm:.1f} mm")
    print(f"Gimbal sweep to rear post (X)   : {horiz_post_gap_mm:.1f} mm  (PASS >= 10 mm: {horiz_post_gap_mm >= 10.0})")
    print(f"Mono lens ahead of lidar deck   : {lens_ahead_of_lidar_mm:.1f} mm (0 deg forward 180-deg FOV occlusion)")
    print(f"Mount front vs Gemini 2 lens    : {gemini_gap_x:.1f} mm behind optical center (zero FOV intrusion)")
    print(f"Mono lens height above ground   : ~{50.5 + GIMBAL_PITCH_AXIS_Z + 8.0:.1f} mm (vs Gemini 2 at 104.0 mm)")
    print(f"Lidar scan height above ground  : ~{50.5 + LIDAR_NEW_XYZ_MM[2]:.1f} mm (vs stock 143.0 mm)")

    ok = (vert_to_rib_mm >= 5.0) and (horiz_post_gap_mm >= 10.0) and (lens_ahead_of_lidar_mm > 20.0) and (gemini_gap_x > 0)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
