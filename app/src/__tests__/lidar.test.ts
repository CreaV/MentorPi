import { describe, expect, it } from 'vitest';

import type { LaserScanMsg } from '../types/ros';
import { processLaserScan } from '../utils/lidar';

describe('processLaserScan', () => {
  it('filters invalid values, out-of-range readings, and <= ignoreRadius self-occlusion points', () => {
    const msg: LaserScanMsg = {
      angle_min: 0,
      angle_max: Math.PI * 2,
      angle_increment: Math.PI / 2,
      range_min: 0.05,
      range_max: 10.0,
      ranges: [
        0.14, // <= 0.16 ignoreRadius (self-occlusion) -> dropped
        null, // rosbridge JSON NaN/Inf -> dropped
        Number.NaN,
        Number.POSITIVE_INFINITY,
        10.0, // >= range_max -> dropped
        0.16, // == ignoreRadius (strict lo < r < hi) -> dropped
        0.5, // angle = 3*pi -> wrapped to pi (back) -> kept
      ],
    };

    const res = processLaserScan(msg, 240, 0.16, 1234);
    expect(res.points).toHaveLength(1);
    expect(res.points[0].r).toBeCloseTo(0.5, 6);
    expect(res.points[0].x).toBeCloseTo(-0.5, 6);
    expect(res.points[0].y).toBeCloseTo(0, 6);
    expect(res.sectors.back).toBeCloseTo(0.5, 6);
    expect(res.sectors.front).toBe(Infinity);
    expect(res.sectors.left).toBe(Infinity);
    expect(res.sectors.right).toBe(Infinity);
    expect(res.updatedAt).toBe(1234);
  });

  it('computes exact 4-sector minimum distances matching base_node.py across [0, 2pi] angles', () => {
    // 8 beams at 0, 45, 90, 135, 180, 225, 270, 315 deg
    // Sector rules from base_node.py:
    //   front: -45..+45 deg inclusive (0, 45, 315)
    //   back:  >135 or <-135 deg (180)
    //   left:  (45, 135] deg (90, 135)
    //   right: [-135, -45) deg (225 = -135, 270 = -90)
    const msg: LaserScanMsg = {
      angle_min: 0,
      angle_max: Math.PI * 2,
      angle_increment: Math.PI / 4,
      range_min: 0.05,
      range_max: 12.0,
      ranges: [
        1.2, // 0 deg -> front
        0.45, // +45 deg -> front (boundary inclusive)
        0.8, // +90 deg -> left
        0.62, // +135 deg -> left
        0.38, // 180 deg -> back
        0.91, // 225 deg (-135) -> right
        0.55, // 270 deg (-90) -> right
        0.75, // 315 deg (-45) -> front (boundary inclusive)
      ],
    };

    const res = processLaserScan(msg, 240, 0.16);
    expect(res.sectors.front).toBeCloseTo(0.45, 6);
    expect(res.sectors.left).toBeCloseTo(0.62, 6);
    expect(res.sectors.back).toBeCloseTo(0.38, 6);
    expect(res.sectors.right).toBeCloseTo(0.55, 6);

    // Check REP-103 coordinates: +x forward (0 deg), +y left (+90 deg)
    expect(res.points[0].x).toBeCloseTo(1.2, 6);
    expect(res.points[0].y).toBeCloseTo(0, 6);
    expect(res.points[2].x).toBeCloseTo(0, 6);
    expect(res.points[2].y).toBeCloseTo(0.8, 6);
  });

  it('decimates high-density scans to maxPoints while preserving closest obstacle in each bucket', () => {
    const count = 720;
    const ranges = new Array<number>(count).fill(4.0);
    // Inject a narrow thin pole right in front at index 1 (0.5 deg)
    ranges[1] = 0.25;
    // Inject a narrow obstacle on the left at index 180 (90 deg)
    ranges[180] = 0.31;

    const msg: LaserScanMsg = {
      angle_min: 0,
      angle_max: Math.PI * 2,
      angle_increment: (Math.PI * 2) / count,
      range_min: 0.05,
      range_max: 12.0,
      ranges,
    };

    const res = processLaserScan(msg, 240, 0.16);
    expect(res.points).toHaveLength(240);
    expect(res.sectors.front).toBeCloseTo(0.25, 6);
    expect(res.sectors.left).toBeCloseTo(0.31, 6);
    expect(res.points.some((p) => Math.abs(p.r - 0.25) < 1e-6)).toBe(true);
    expect(res.points.some((p) => Math.abs(p.r - 0.31) < 1e-6)).toBe(true);
  });
});
