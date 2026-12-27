import { describe, expect, it, vi } from 'vitest';

import { SafetyController } from '../ros/safetyController';
import type { OccupancyGridInfo } from '../types/ros';
import { yawFromQuat } from '../utils/attitude';
import {
  angleFromDrag,
  buildGoalPoseMsg,
  buildInitialPoseMsg,
  isNavStateActive,
  mapMetersToPixel,
  originYawFromInfo,
  pixelToMapMeters,
  poseDistance,
  screenToMapMeters,
  serializeNavCommand,
  yawToQuaternion,
} from '../utils/mapCoords';

const SAMPLE_INFO: OccupancyGridInfo = {
  resolution: 0.05,
  width: 200,
  height: 100,
  origin: {
    position: { x: -4.0, y: -2.0, z: 0 },
    orientation: { x: 0, y: 0, z: 0, w: 1 },
  },
};

describe('mapCoords & navigation payload utilities', () => {
  it('round-trips mapMetersToPixel <-> pixelToMapMeters with Y-flip matching occupancyPng', () => {
    // Map origin (bottom-left in ROS) maps to (px=0, py=height) in PNG coordinates
    const bottomLeft = mapMetersToPixel(-4.0, -2.0, SAMPLE_INFO);
    expect(bottomLeft).toEqual({ px: 0, py: 100 });

    // Top-right in ROS (-4 + 200*0.05 = +6, -2 + 100*0.05 = +3) maps to (px=200, py=0)
    const topRight = mapMetersToPixel(6.0, 3.0, SAMPLE_INFO);
    expect(topRight).toEqual({ px: 200, py: 0 });

    // Arbitrary points round-trip accurately
    for (const pt of [
      { x: 0, y: 0 },
      { x: 1.37, y: -0.82 },
      { x: -3.5, y: 2.25 },
    ]) {
      const px = mapMetersToPixel(pt.x, pt.y, SAMPLE_INFO);
      const back = pixelToMapMeters(px.px, px.py, SAMPLE_INFO);
      expect(back.x).toBeCloseTo(pt.x, 8);
      expect(back.y).toBeCloseTo(pt.y, 8);
    }
  });

  it('inverts Map2DView centered pan/zoom transform in screenToMapMeters', () => {
    const containerW = 800;
    const containerH = 400;
    const displayW = 400; // baseScale = 2 px per map cell
    const displayH = 200;

    // Identity transform: center of viewport -> center of map grid (px=100, py=50 -> x=1.0, y=0.5)
    const center = screenToMapMeters(
      400,
      200,
      containerW,
      containerH,
      displayW,
      displayH,
      { scale: 1, tx: 0, ty: 0 },
      SAMPLE_INFO,
    );
    expect(center).not.toBeNull();
    expect(center!.x).toBeCloseTo(1.0, 6);
    expect(center!.y).toBeCloseTo(0.5, 6);

    // Zoomed & panned transform: forward-project a known map point and invert it
    const target = { x: 2.35, y: -0.65 };
    const { px, py } = mapMetersToPixel(target.x, target.y, SAMPLE_INFO);
    const transform = { scale: 2.5, tx: 48, ty: -32 };

    const localX = (px / SAMPLE_INFO.width) * displayW;
    const localY = (py / SAMPLE_INFO.height) * displayH;
    const sx = containerW / 2 + (localX - displayW / 2) * transform.scale + transform.tx;
    const sy = containerH / 2 + (localY - displayH / 2) * transform.scale + transform.ty;

    const recovered = screenToMapMeters(
      sx,
      sy,
      containerW,
      containerH,
      displayW,
      displayH,
      transform,
      SAMPLE_INFO,
    );
    expect(recovered).not.toBeNull();
    expect(recovered!.x).toBeCloseTo(target.x, 6);
    expect(recovered!.y).toBeCloseTo(target.y, 6);

    // Out-of-bounds tap (outside map canvas) returns null
    const outside = screenToMapMeters(
      10,
      10,
      containerW,
      containerH,
      displayW,
      displayH,
      { scale: 1, tx: 0, ty: 0 },
      SAMPLE_INFO,
    );
    expect(outside).toBeNull();

    // Invalid scale returns null
    expect(
      screenToMapMeters(400, 200, containerW, containerH, displayW, displayH, { scale: 0, tx: 0, ty: 0 }, SAMPLE_INFO),
    ).toBeNull();
  });

  it('computes ROS map yaw from screen drag (screen +y down -> map -y)', () => {
    expect(angleFromDrag(20, 0)).toBeCloseTo(0, 6); // right -> +x (0)
    expect(angleFromDrag(0, -20)).toBeCloseTo(Math.PI / 2, 6); // up -> +y (+90 deg)
    expect(angleFromDrag(-20, 0)).toBeCloseTo(Math.PI, 6); // left -> -x (180 deg)
    expect(angleFromDrag(0, 20)).toBeCloseTo(-Math.PI / 2, 6); // down -> -y (-90 deg)
    expect(angleFromDrag(10, -10)).toBeCloseTo(Math.PI / 4, 6); // up-right -> +45 deg
    expect(angleFromDrag(0, 0)).toBe(0);
    expect(angleFromDrag(Number.NaN, 5)).toBe(0);
  });

  it('converts yawToQuaternion with unit norm and exact yawFromQuat round-trip', () => {
    for (const yaw of [0, Math.PI / 4, Math.PI / 2, -Math.PI / 2, -2.35, 2.9]) {
      const q = yawToQuaternion(yaw);
      expect(q.x).toBe(0);
      expect(q.y).toBe(0);
      expect(Math.hypot(q.x, q.y, q.z, q.w)).toBeCloseTo(1, 10);
      expect(yawFromQuat(q)).toBeCloseTo(yaw, 8);
    }
    expect(poseDistance({ x: 1, y: 2 }, { x: 4, y: 6 })).toBeCloseTo(5, 8);
  });

  it('builds valid /goal_pose, /initialpose, and /nav/command wire payloads', () => {
    const goal = buildGoalPoseMsg({ x: 1.5, y: -0.5, yaw: Math.PI / 2 });
    expect(goal.header.frame_id).toBe('map');
    expect(goal.pose.position).toEqual({ x: 1.5, y: -0.5, z: 0 });
    expect(yawFromQuat(goal.pose.orientation)).toBeCloseTo(Math.PI / 2, 6);

    const init = buildInitialPoseMsg({ x: 0.2, y: 0.4, yaw: -0.5 });
    expect(init.header.frame_id).toBe('map');
    expect(init.pose.covariance).toHaveLength(36);
    expect(init.pose.covariance[0]).toBe(0.25);
    expect(init.pose.covariance[7]).toBe(0.25);
    expect(init.pose.covariance[35]).toBeCloseTo(0.0685389, 5);
    expect(yawFromQuat(init.pose.pose.orientation)).toBeCloseTo(-0.5, 6);

    const navJson = serializeNavCommand({
      cmd: 'navigate_waypoints',
      waypoints: [{ id: 'wp_1', name: '客厅', x: 1.2, y: 0.3, yaw: 0.5 }],
      loop: true,
    });
    expect(JSON.parse(navJson)).toEqual({
      cmd: 'navigate_waypoints',
      waypoints: [{ id: 'wp_1', name: '客厅', x: 1.2, y: 0.3, yaw: 0.5 }],
      loop: true,
    });

    const saveJson = serializeNavCommand({
      cmd: 'save_waypoint',
      waypoint: { id: 'wp_2', name: '充电点', x: 0, y: 0, yaw: 0, created_at: 1700000000 },
    });
    expect(JSON.parse(saveJson)).toEqual({
      cmd: 'save_waypoint',
      waypoint: { id: 'wp_2', name: '充电点', x: 0, y: 0, yaw: 0, created_at: 1700000000 },
    });

    expect(JSON.parse(serializeNavCommand({ cmd: 'manual_override' }))).toEqual({
      cmd: 'manual_override',
    });

    expect(isNavStateActive('planning')).toBe(true);
    expect(isNavStateActive('navigating')).toBe(true);
    expect(isNavStateActive('replanning')).toBe(true);
    expect(isNavStateActive('paused')).toBe(true);
    expect(isNavStateActive('idle')).toBe(false);
    expect(isNavStateActive('succeeded')).toBe(false);
    expect(isNavStateActive('failed')).toBe(false);
    expect(isNavStateActive('canceled')).toBe(false);
    expect(isNavStateActive(null)).toBe(false);
  });

  it('cancels active navigation via SafetyController E-Stop hook only when nav is active', async () => {
    let navActive = true;
    const onNavCancel = vi.fn().mockResolvedValue(undefined);
    const onMotionStop = vi.fn().mockResolvedValue(undefined);
    const ctrl = new SafetyController({
      publishTwist: () => undefined,
      onMotionStop,
      onNavCancel,
      isNavActive: () => navActive,
    });

    await ctrl.triggerEStop();
    expect(onMotionStop).toHaveBeenCalledTimes(1);
    expect(onNavCancel).toHaveBeenCalledTimes(1);

    // When nav is idle, E-Stop should not invoke onNavCancel
    ctrl.unlockEStop();
    navActive = false;
    await ctrl.triggerEStop();
    expect(onMotionStop).toHaveBeenCalledTimes(2);
    expect(onNavCancel).toHaveBeenCalledTimes(1);

    ctrl.dispose();
  });

  it('handles rotated OccupancyGrid origin yaw 1:1 with planner world_to_grid / grid_to_world', () => {
    const originYaw = Math.PI / 2; // +90 deg CCW rotated grid
    const rotatedInfo: OccupancyGridInfo = {
      resolution: 0.05,
      width: 200,
      height: 100,
      origin: {
        position: { x: 1.0, y: 2.0, z: 0 },
        orientation: yawToQuaternion(originYaw),
      },
    };

    expect(originYawFromInfo(SAMPLE_INFO)).toBe(0);
    expect(originYawFromInfo(rotatedInfo)).toBeCloseTo(originYaw, 8);

    // A point +1.0m along the grid's +x axis (lx=1, ly=0) sits in world frame at (1, 3)
    const alongGridX = mapMetersToPixel(1.0, 3.0, rotatedInfo);
    expect(alongGridX.px).toBeCloseTo(20, 6); // 1.0 / 0.05
    expect(alongGridX.py).toBeCloseTo(100, 6); // height - 0

    // A point +2.0m along the grid's +y axis (lx=0, ly=2) sits in world frame at (-1, 2)
    const alongGridY = mapMetersToPixel(-1.0, 2.0, rotatedInfo);
    expect(alongGridY.px).toBeCloseTo(0, 6);
    expect(alongGridY.py).toBeCloseTo(60, 6); // 100 - 2.0 / 0.05

    // Round-trip arbitrary world coordinates + screenToMapMeters with rotated origin
    for (const pt of [
      { x: 0.25, y: 3.75 },
      { x: -1.5, y: 5.2 },
    ]) {
      const px = mapMetersToPixel(pt.x, pt.y, rotatedInfo);
      const back = pixelToMapMeters(px.px, px.py, rotatedInfo);
      expect(back.x).toBeCloseTo(pt.x, 8);
      expect(back.y).toBeCloseTo(pt.y, 8);

      const sx = 400 + ((px.px / rotatedInfo.width) * 400 - 200);
      const sy = 200 + ((px.py / rotatedInfo.height) * 200 - 100);
      const fromScreen = screenToMapMeters(
        sx,
        sy,
        800,
        400,
        400,
        200,
        { scale: 1, tx: 0, ty: 0 },
        rotatedInfo,
      );
      expect(fromScreen).not.toBeNull();
      expect(fromScreen!.x).toBeCloseTo(pt.x, 6);
      expect(fromScreen!.y).toBeCloseTo(pt.y, 6);
    }

    // angleFromDrag incorporates rotated originYaw and wraps cleanly into [-pi, pi]
    expect(angleFromDrag(20, 0, Math.PI / 2)).toBeCloseTo(Math.PI / 2, 6);
    expect(angleFromDrag(0, -20, Math.PI / 2)).toBeCloseTo(-Math.PI, 6);
    expect(angleFromDrag(0, 20, Math.PI / 2)).toBeCloseTo(0, 6);
  });
});
