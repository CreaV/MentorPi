import type { Pose2D } from '../types/app';
import type { Quaternion } from '../types/ros';

/**
 * Calibrated base_link -> imu_link static mounting rotation (-90 deg yaw about +Z).
 * Verified on real RRCLite hardware (2026-12-22): IMU +Y = body +X, IMU -X = body +Y, +Z aligned.
 */
export const DEFAULT_BASE_FROM_IMU: Readonly<Quaternion> = {
  x: 0,
  y: 0,
  z: -Math.SQRT1_2,
  w: Math.SQRT1_2,
};

export interface BodyAttitudeDegrees {
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
}

const RAD_TO_DEG = 180 / Math.PI;

/** Normalize a quaternion; returns null if zero-length or non-finite. */
export function normalizeQuaternion(q: Quaternion): Quaternion | null {
  if (
    !Number.isFinite(q.x) ||
    !Number.isFinite(q.y) ||
    !Number.isFinite(q.z) ||
    !Number.isFinite(q.w)
  ) {
    return null;
  }
  const norm = Math.hypot(q.x, q.y, q.z, q.w);
  if (!Number.isFinite(norm) || norm < 1e-6) {
    return null;
  }
  return {
    x: q.x / norm,
    y: q.y / norm,
    z: q.z / norm,
    w: q.w / norm,
  };
}

/**
 * Compute body-frame ZYX Roll/Pitch/Yaw (degrees, ROS REP-103) from IMU world quaternion
 * and base_link -> imu_link mounting quaternion:
 *   q_world_base = q_world_imu * inverse(q_base_imu)
 * Matches src/mentorpi_supervisor/foxglove_layout/rrclite_car.ts exactly.
 */
export function computeBodyAttitude(
  imuQuat: Quaternion,
  baseFromImuQuat: Quaternion = DEFAULT_BASE_FROM_IMU,
): BodyAttitudeDegrees | null {
  const a = normalizeQuaternion(imuQuat);
  const baseFromImu = normalizeQuaternion(baseFromImuQuat);
  if (!a || !baseFromImu) {
    return null;
  }

  // Inverse of a unit quaternion is its conjugate.
  const b = {
    x: -baseFromImu.x,
    y: -baseFromImu.y,
    z: -baseFromImu.z,
    w: baseFromImu.w,
  };

  const x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  const y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  const z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  const w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;

  const rollDeg = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * RAD_TO_DEG;
  const sinPitch = Math.max(-1, Math.min(1, 2 * (w * y - z * x)));
  const pitchDeg = Math.asin(sinPitch) * RAD_TO_DEG;
  const yawDeg = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * RAD_TO_DEG;

  return { rollDeg, pitchDeg, yawDeg };
}

/** Extract planar yaw angle (radians, [-pi, pi]) from a quaternion. */
export function yawFromQuat(q: Quaternion): number {
  const n = normalizeQuaternion(q);
  if (!n) {
    return 0;
  }
  const sinyCosp = 2 * (n.w * n.z + n.x * n.y);
  const cosyCosp = 1 - 2 * (n.y * n.y + n.z * n.z);
  return Math.atan2(sinyCosp, cosyCosp);
}

/** Wrap an angle in radians into (-pi, pi]. */
export function wrapPi(rad: number): number {
  if (!Number.isFinite(rad)) {
    return 0;
  }
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) {
    a += 2 * Math.PI;
  }
  return a - Math.PI;
}

/**
 * Compose map -> odom and odom -> base_link into a 2D robot pose in the map frame.
 * Falls back to odomPose when mapToOdom is unavailable.
 */
export function composePose2D(mapToOdom: Pose2D | null, odomPose: Pose2D): Pose2D {
  if (!mapToOdom) {
    return {
      x: odomPose.x,
      y: odomPose.y,
      yaw: wrapPi(odomPose.yaw),
    };
  }
  const c = Math.cos(mapToOdom.yaw);
  const s = Math.sin(mapToOdom.yaw);
  return {
    x: mapToOdom.x + c * odomPose.x - s * odomPose.y,
    y: mapToOdom.y + s * odomPose.x + c * odomPose.y,
    yaw: wrapPi(mapToOdom.yaw + odomPose.yaw),
  };
}
