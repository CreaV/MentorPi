import type { LidarPoint, LidarSectors, LidarState } from '../types/app';
import type { LaserScanMsg } from '../types/ros';

export const DEFAULT_LIDAR_MAX_POINTS = 240;
export const DEFAULT_LIDAR_IGNORE_RADIUS = 0.16; // matches base_node.py guard_ignore_radius

const QUARTER_PI = Math.PI / 4;
const THREE_QUARTER_PI = 3 * QUARTER_PI;

/**
 * Filter, compute 4-sector minimum distances (matching mentorpi_base/base_node.py _scan_cb),
 * and decimate a ROS LaserScan into REP-103 2D points (+x forward, +y left).
 */
export function processLaserScan(
  msg: LaserScanMsg,
  maxPoints: number = DEFAULT_LIDAR_MAX_POINTS,
  ignoreRadius: number = DEFAULT_LIDAR_IGNORE_RADIUS,
  now: number = Date.now(),
): LidarState {
  let front = Infinity;
  let back = Infinity;
  let left = Infinity;
  let right = Infinity;

  const ranges = Array.isArray(msg.ranges) ? msg.ranges : [];
  const lo = Math.max(
    Number.isFinite(msg.range_min) ? msg.range_min : 0,
    ignoreRadius,
  );
  const hi = Number.isFinite(msg.range_max) && msg.range_max > 0 ? msg.range_max : Infinity;
  const angleMin = Number.isFinite(msg.angle_min) ? msg.angle_min : 0;
  const angleInc = Number.isFinite(msg.angle_increment) ? msg.angle_increment : 0;

  const validPoints: LidarPoint[] = [];

  for (let i = 0; i < ranges.length; i++) {
    const r = ranges[i];
    const rawAngle = angleMin + i * angleInc;
    if (r === null || r === undefined || typeof r !== 'number' || !Number.isFinite(r)) {
      continue;
    }
    if (!(r > lo && r < hi)) {
      continue;
    }

    const ang = Math.atan2(Math.sin(rawAngle), Math.cos(rawAngle)); // wrap [-pi, pi]

    // Exact 90-degree sector partition from base_node.py _scan_cb
    if (ang >= -QUARTER_PI && ang <= QUARTER_PI) {
      if (r < front) front = r;
    } else if (ang > THREE_QUARTER_PI || ang < -THREE_QUARTER_PI) {
      if (r < back) back = r;
    } else if (ang > 0) {
      if (r < left) left = r;
    } else {
      if (r < right) right = r;
    }

    validPoints.push({
      x: r * Math.cos(ang),
      y: r * Math.sin(ang),
      r,
      angle: ang,
    });
  }

  let points: LidarPoint[];
  if (maxPoints <= 0) {
    points = [];
  } else if (validPoints.length <= maxPoints) {
    points = validPoints;
  } else {
    // Min-range bucketed decimation so narrow nearby obstacles are never dropped.
    points = new Array<LidarPoint>(maxPoints);
    const total = validPoints.length;
    for (let b = 0; b < maxPoints; b++) {
      const start = Math.floor((b * total) / maxPoints);
      const end = Math.max(start + 1, Math.floor(((b + 1) * total) / maxPoints));
      let closest = validPoints[start];
      for (let j = start + 1; j < end; j++) {
        if (validPoints[j].r < closest.r) {
          closest = validPoints[j];
        }
      }
      points[b] = closest;
    }
  }

  const sectors: LidarSectors = { front, back, left, right };
  const rangeMax = Number.isFinite(msg.range_max) && msg.range_max > 0 ? msg.range_max : 12.0;

  return {
    points,
    sectors,
    rangeMax,
    updatedAt: now,
  };
}
