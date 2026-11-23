"""Pure-Python data structures shared by tracker, range fusion, and controller."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional
import numpy as np


class FollowState(str, Enum):
    IDLE = 'idle'
    ACQUIRING = 'acquiring'
    TRACKING = 'tracking'
    COASTING = 'coasting'
    SEARCHING = 'searching'
    LOST = 'lost'


@dataclass(frozen=True)
class Detection2D:
    """Single detected person in image pixel coordinates."""
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    score: float
    img_w: int
    img_h: int
    appearance: Optional[np.ndarray] = None  # L1-normalized HSV torso histogram

    @property
    def cx(self) -> float:
        return 0.5 * (self.x_min + self.x_max)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y_min + self.y_max)

    @property
    def width(self) -> float:
        return max(1.0, self.x_max - self.x_min)

    @property
    def height(self) -> float:
        return max(1.0, self.y_max - self.y_min)

    @property
    def norm_ex(self) -> float:
        """Normalized horizontal offset in [-1, 1] (+1 = right edge)."""
        return (self.cx - 0.5 * self.img_w) / max(1.0, 0.5 * self.img_w)

    @property
    def norm_ey(self) -> float:
        """Normalized vertical offset in [-1, 1] (+1 = bottom edge)."""
        return (self.cy - 0.5 * self.img_h) / max(1.0, 0.5 * self.img_h)


@dataclass(frozen=True)
class OdomPose:
    """Robot 2D pose in odom frame (REP-103: +x forward, +y left, +yaw CCW)."""
    x: float
    y: float
    yaw: float
    wz: float = 0.0
    stamp: float = 0.0


@dataclass(frozen=True)
class LaserScanData:
    """Minimal pure-Python view of sensor_msgs/LaserScan."""
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: np.ndarray
    stamp: float = 0.0


@dataclass(frozen=True)
class RangeMeasurement:
    """Fused target range estimate with provenance and uncertainty."""
    distance_m: float
    source: str       # 'depth' | 'lidar' | 'mono_bbox'
    sigma_m: float    # measurement std-dev for Kalman filter


@dataclass
class TargetEstimate:
    """Tracked person state expressed in both odom and base_link frames."""
    state: FollowState
    x_odom: float = 0.0
    y_odom: float = 0.0
    vx_odom: float = 0.0
    vy_odom: float = 0.0
    bearing_base_rad: float = 0.0
    distance_m: float = 0.0
    range_source: str = 'none'
    matched_detection: Optional[Detection2D] = None
    time_since_seen: float = 0.0
    last_bearing_sign: float = 1.0  # +1 left, -1 right for search sweep


@dataclass(frozen=True)
class GimbalCommand:
    yaw_deg: float
    pitch_deg: float


@dataclass(frozen=True)
class ChassisCommand:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    notes: tuple[str, ...] = field(default_factory=tuple)
