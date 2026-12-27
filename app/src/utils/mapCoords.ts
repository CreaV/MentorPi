import type { Pose2D } from '../types/app';
import type {
  NavState,
  NavWaypoint,
  OccupancyGridInfo,
  PoseStampedMsg,
  PoseWithCovarianceStampedMsg,
  Quaternion,
} from '../types/ros';
import { wrapPi, yawFromQuat } from './attitude';

export interface MapPixel {
  px: number;
  py: number;
}

export interface MapPoint {
  x: number;
  y: number;
}

export interface MapViewportTransform {
  scale: number;
  tx: number;
  ty: number;
}

/**
 * Extract planar origin yaw (radians) from OccupancyGridInfo.origin.orientation.
 * Returns 0 for missing or identity orientation.
 */
export function originYawFromInfo(info: OccupancyGridInfo): number {
  const q = info?.origin?.orientation;
  if (!q) {
    return 0;
  }
  if (q.x === 0 && q.y === 0 && q.z === 0 && q.w === 1) {
    return 0;
  }
  const yaw = yawFromQuat(q);
  return Number.isFinite(yaw) && Math.abs(yaw) > 1e-12 ? yaw : 0;
}

/**
 * Convert ROS map coordinates (meters, +x right, +y up) to Y-flipped OccupancyGrid PNG pixel
 * coordinates (origin top-left, +px right, +py down), matching occupancyPng.ts and
 * mentorpi_nav/planner.py Costmap2D.world_to_grid (including rotated grid origins).
 */
export function mapMetersToPixel(x: number, y: number, info: OccupancyGridInfo): MapPixel {
  const ox = info.origin.position.x;
  const oy = info.origin.position.y;
  const res = info.resolution;
  const dx = x - ox;
  const dy = y - oy;
  const originYaw = originYawFromInfo(info);
  let lx = dx;
  let ly = dy;
  if (originYaw !== 0) {
    const c = Math.cos(originYaw);
    const s = Math.sin(originYaw);
    lx = c * dx + s * dy;
    ly = -s * dx + c * dy;
  }
  return {
    px: lx / res,
    py: info.height - ly / res,
  };
}

/**
 * Convert Y-flipped OccupancyGrid PNG pixel coordinates back to ROS map meters
 * (matching mentorpi_nav/planner.py Costmap2D.grid_to_world for rotated grid origins).
 */
export function pixelToMapMeters(px: number, py: number, info: OccupancyGridInfo): MapPoint {
  const ox = info.origin.position.x;
  const oy = info.origin.position.y;
  const res = info.resolution;
  const lx = px * res;
  const ly = (info.height - py) * res;
  const originYaw = originYawFromInfo(info);
  if (originYaw !== 0) {
    const c = Math.cos(originYaw);
    const s = Math.sin(originYaw);
    return {
      x: ox + c * lx - s * ly,
      y: oy + s * lx + c * ly,
    };
  }
  return {
    x: ox + lx,
    y: oy + ly,
  };
}

/**
 * Convert a touch/pointer position (sx, sy) inside the Map2DView viewport container
 * into ROS map coordinates (meters), inverting the centered translate + scale transform.
 * Returns null if geometry is invalid or the point falls outside the map grid bounds.
 */
export function screenToMapMeters(
  sx: number,
  sy: number,
  containerW: number,
  containerH: number,
  displayW: number,
  displayH: number,
  transform: MapViewportTransform,
  info: OccupancyGridInfo,
): MapPoint | null {
  if (
    !Number.isFinite(sx) ||
    !Number.isFinite(sy) ||
    !Number.isFinite(containerW) ||
    !Number.isFinite(containerH) ||
    !Number.isFinite(displayW) ||
    !Number.isFinite(displayH) ||
    !Number.isFinite(transform.scale) ||
    !Number.isFinite(transform.tx) ||
    !Number.isFinite(transform.ty) ||
    containerW <= 0 ||
    containerH <= 0 ||
    displayW <= 0 ||
    displayH <= 0 ||
    transform.scale <= 0 ||
    info.width <= 0 ||
    info.height <= 0 ||
    info.resolution <= 0
  ) {
    return null;
  }

  // Inverse of Map2DView's centered transform: [{ translateX: tx }, { translateY: ty }, { scale }]
  const dxCenter = sx - containerW / 2;
  const dyCenter = sy - containerH / 2;
  const localX = (dxCenter - transform.tx) / transform.scale + displayW / 2;
  const localY = (dyCenter - transform.ty) / transform.scale + displayH / 2;

  const px = (localX / displayW) * info.width;
  const py = (localY / displayH) * info.height;

  if (px < 0 || px > info.width || py < 0 || py > info.height) {
    return null;
  }

  return pixelToMapMeters(px, py, info);
}

/** Convert planar yaw (radians, CCW around +Z) to a unit ROS Quaternion. */
export function yawToQuaternion(yaw: number): Quaternion {
  const half = Number.isFinite(yaw) ? yaw * 0.5 : 0;
  return {
    x: 0,
    y: 0,
    z: Math.sin(half),
    w: Math.cos(half),
  };
}

/**
 * Compute ROS map yaw angle (radians) from a screen drag vector, accounting for optional
 * rotated OccupancyGrid originYaw.
 * Screen +x maps to grid +x, while screen +y (down) maps to grid -y (since grid +y is up).
 */
export function angleFromDrag(dxScreen: number, dyScreen: number, originYaw = 0): number {
  if (!Number.isFinite(dxScreen) || !Number.isFinite(dyScreen)) {
    return 0;
  }
  if (dxScreen === 0 && dyScreen === 0) {
    return 0;
  }
  const dyMap = dyScreen === 0 ? 0 : -dyScreen;
  const raw = Math.atan2(dyMap, dxScreen);
  if (!Number.isFinite(originYaw) || originYaw === 0) {
    return raw;
  }
  return wrapPi(raw + originYaw);
}

/** Planar Euclidean distance (meters) between two 2D poses/points. */
export function poseDistance(
  a: { x: number; y: number },
  b: { x: number; y: number },
): number {
  return Math.hypot(a.x - b.x, a.y - b.y);
}

/** True when navigation is actively planning, navigating, replanning, or paused. */
export function isNavStateActive(state: NavState | null | undefined): boolean {
  return (
    state === 'planning' ||
    state === 'navigating' ||
    state === 'replanning' ||
    state === 'paused'
  );
}

/** Build a ROS 2 geometry_msgs/msg/PoseStamped payload for /goal_pose. */
export function buildGoalPoseMsg(pose: Pose2D, frameId = 'map'): PoseStampedMsg {
  return {
    header: { frame_id: frameId },
    pose: {
      position: { x: pose.x, y: pose.y, z: 0 },
      orientation: yawToQuaternion(pose.yaw),
    },
  };
}

/** Build a ROS 2 geometry_msgs/msg/PoseWithCovarianceStamped payload for /initialpose. */
export function buildInitialPoseMsg(
  pose: Pose2D,
  frameId = 'map',
): PoseWithCovarianceStampedMsg {
  const covariance = new Array<number>(36).fill(0);
  covariance[0] = 0.25; // x variance (0.5m)^2
  covariance[7] = 0.25; // y variance (0.5m)^2
  covariance[35] = 0.06853891909122467; // yaw variance (~15 deg)^2
  return {
    header: { frame_id: frameId },
    pose: {
      pose: {
        position: { x: pose.x, y: pose.y, z: 0 },
        orientation: yawToQuaternion(pose.yaw),
      },
      covariance,
    },
  };
}

export type NavCommandPayload =
  | {
      cmd: 'navigate_waypoints';
      waypoints: Array<{ id?: string; name?: string; x: number; y: number; yaw: number }>;
      loop: boolean;
    }
  | {
      cmd: 'save_waypoint';
      waypoint: NavWaypoint;
    }
  | {
      cmd: 'delete_waypoint';
      id: string;
    }
  | {
      cmd: 'rename_waypoint';
      id: string;
      name: string;
    }
  | {
      cmd: 'skip_waypoint';
    }
  | {
      cmd: 'manual_override';
    };

/** Serialize a /nav/command JSON payload matching mentorpi_nav's wire contract. */
export function serializeNavCommand(payload: NavCommandPayload): string {
  return JSON.stringify(payload);
}
