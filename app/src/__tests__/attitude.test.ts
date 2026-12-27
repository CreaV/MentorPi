import { describe, expect, it } from 'vitest';

import type { Quaternion } from '../types/ros';
import {
  DEFAULT_BASE_FROM_IMU,
  composePose2D,
  computeBodyAttitude,
  normalizeQuaternion,
  wrapPi,
  yawFromQuat,
} from '../utils/attitude';

/** Build a ZYX quaternion from Euler angles in degrees (ROS fixed-axis RPY). */
function quatFromRpyDeg(rollDeg: number, pitchDeg: number, yawDeg: number): Quaternion {
  const deg2rad = Math.PI / 180;
  const r = (rollDeg * deg2rad) / 2;
  const p = (pitchDeg * deg2rad) / 2;
  const y = (yawDeg * deg2rad) / 2;
  const cr = Math.cos(r);
  const sr = Math.sin(r);
  const cp = Math.cos(p);
  const sp = Math.sin(p);
  const cy = Math.cos(y);
  const sy = Math.sin(y);
  return {
    x: sr * cp * cy - cr * sp * sy,
    y: cr * sp * cy + sr * cp * sy,
    z: cr * cp * sy - sr * sp * cy,
    w: cr * cp * cy + sr * sp * sy,
  };
}

function mulQuat(a: Quaternion, b: Quaternion): Quaternion {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

/** Build a zero-yaw IMU world quaternion consistent with a measured static specific-force vector. */
function imuQuatFromStaticAccel(ax: number, ay: number, az: number): Quaternion {
  const rollRad = Math.atan2(ay, az);
  const pitchRad = Math.atan2(-ax, Math.hypot(ay, az));
  const deg = 180 / Math.PI;
  return quatFromRpyDeg(rollRad * deg, pitchRad * deg, 0);
}

describe('attitude utilities', () => {
  it('defines DEFAULT_BASE_FROM_IMU as unit -90 deg yaw quaternion', () => {
    const norm = Math.hypot(
      DEFAULT_BASE_FROM_IMU.x,
      DEFAULT_BASE_FROM_IMU.y,
      DEFAULT_BASE_FROM_IMU.z,
      DEFAULT_BASE_FROM_IMU.w,
    );
    expect(norm).toBeCloseTo(1, 10);
    expect(yawFromQuat(DEFAULT_BASE_FROM_IMU)).toBeCloseTo(-Math.PI / 2, 10);
  });

  it('returns zero roll/pitch/yaw when IMU matches calibrated mounting orientation', () => {
    const res = computeBodyAttitude(DEFAULT_BASE_FROM_IMU);
    expect(res).not.toBeNull();
    expect(res!.rollDeg).toBeCloseTo(0, 6);
    expect(res!.pitchDeg).toBeCloseTo(0, 6);
    expect(res!.yawDeg).toBeCloseTo(0, 6);
  });

  it('matches real-robot nose-up calibration from docs/handoff.md (Roll +2.2 deg, Pitch -23.5 deg)', () => {
    // Real-robot hardware test (2026-12-22):
    // Body tilted nose-up (REP-103 negative pitch): Roll +2.2 deg, Pitch -23.5 deg.
    const bodyQuat = quatFromRpyDeg(2.2, -23.5, 15.0);
    const imuQuat = mulQuat(bodyQuat, DEFAULT_BASE_FROM_IMU);

    const res = computeBodyAttitude(imuQuat, DEFAULT_BASE_FROM_IMU);
    expect(res).not.toBeNull();
    expect(res!.rollDeg).toBeCloseTo(2.2, 4);
    expect(res!.pitchDeg).toBeCloseTo(-23.5, 4);
    expect(res!.yawDeg).toBeCloseTo(15.0, 4);

    // Also verify directly from the real-robot static IMU accel (-0.375, +3.812, +8.815) m/s^2
    const accelImuQuat = imuQuatFromStaticAccel(-0.375, 3.812, 8.815);
    const fromAccel = computeBodyAttitude(accelImuQuat, DEFAULT_BASE_FROM_IMU);
    expect(fromAccel).not.toBeNull();
    expect(fromAccel!.rollDeg).toBeGreaterThan(1.5);
    expect(fromAccel!.rollDeg).toBeLessThan(3.0);
    expect(fromAccel!.pitchDeg).toBeCloseTo(-23.4, 0);
  });

  it('matches real-robot left-side-up calibration from docs/handoff.md (Roll +29.0 deg, Pitch +1.6 deg)', () => {
    const bodyQuat = quatFromRpyDeg(29.0, 1.6, -40.0);
    const imuQuat = mulQuat(bodyQuat, DEFAULT_BASE_FROM_IMU);

    const res = computeBodyAttitude(imuQuat, DEFAULT_BASE_FROM_IMU);
    expect(res).not.toBeNull();
    expect(res!.rollDeg).toBeCloseTo(29.0, 4);
    expect(res!.pitchDeg).toBeCloseTo(1.6, 4);
    expect(res!.yawDeg).toBeCloseTo(-40.0, 4);

    // Also verify from real-robot static IMU accel (-4.572, -0.261, +8.288) m/s^2
    const accelImuQuat = imuQuatFromStaticAccel(-4.572, -0.261, 8.288);
    const fromAccel = computeBodyAttitude(accelImuQuat, DEFAULT_BASE_FROM_IMU);
    expect(fromAccel).not.toBeNull();
    expect(fromAccel!.rollDeg).toBeCloseTo(28.9, 0);
    expect(fromAccel!.pitchDeg).toBeCloseTo(1.6, 0);
  });

  it('normalizes non-unit quaternions and rejects zero or non-finite quaternions', () => {
    const scaled = {
      x: DEFAULT_BASE_FROM_IMU.x * 3,
      y: DEFAULT_BASE_FROM_IMU.y * 3,
      z: DEFAULT_BASE_FROM_IMU.z * 3,
      w: DEFAULT_BASE_FROM_IMU.w * 3,
    };
    const res = computeBodyAttitude(scaled);
    expect(res).not.toBeNull();
    expect(res!.rollDeg).toBeCloseTo(0, 6);
    expect(res!.pitchDeg).toBeCloseTo(0, 6);

    expect(normalizeQuaternion({ x: 0, y: 0, z: 0, w: 0 })).toBeNull();
    expect(normalizeQuaternion({ x: Number.NaN, y: 0, z: 0, w: 1 })).toBeNull();
    expect(computeBodyAttitude({ x: 0, y: 0, z: 0, w: 0 })).toBeNull();
  });

  it('computes yawFromQuat accurately across quadrants', () => {
    expect(yawFromQuat(quatFromRpyDeg(0, 0, 0))).toBeCloseTo(0, 6);
    expect(yawFromQuat(quatFromRpyDeg(0, 0, 90))).toBeCloseTo(Math.PI / 2, 6);
    expect(yawFromQuat(quatFromRpyDeg(0, 0, -90))).toBeCloseTo(-Math.PI / 2, 6);
    expect(Math.abs(yawFromQuat(quatFromRpyDeg(0, 0, 180)))).toBeCloseTo(Math.PI, 6);
  });

  it('composes 2D poses accurately and falls back to odom when mapToOdom is null', () => {
    const odom = { x: 2.0, y: 0.5, yaw: 0.25 };
    expect(composePose2D(null, odom)).toEqual({ x: 2.0, y: 0.5, yaw: 0.25 });

    // map -> odom translated (1, 2) and rotated +90 deg
    const composed = composePose2D({ x: 1, y: 2, yaw: Math.PI / 2 }, { x: 3, y: 0, yaw: Math.PI / 2 });
    expect(composed.x).toBeCloseTo(1, 6);
    expect(composed.y).toBeCloseTo(5, 6);
    expect(Math.abs(composed.yaw)).toBeCloseTo(Math.PI, 6);

    // Angle wrapping check
    expect(wrapPi(3 * Math.PI / 2)).toBeCloseTo(-Math.PI / 2, 6);
    expect(wrapPi(-3 * Math.PI / 2)).toBeCloseTo(Math.PI / 2, 6);
  });
});
