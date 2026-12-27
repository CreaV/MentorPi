import AsyncStorage from '@react-native-async-storage/async-storage';
import { create } from 'zustand';

import {
  SPEED_GEARS,
  type CameraFrameState,
  type ConnectionPreset,
  type DrawerTab,
  type LidarState,
  type MainViewportMode,
  type Map2DState,
  type PipContentMode,
  type PointCloud3DState,
  type PointCloudSourceMode,
  type RobotStoreState,
  type SpeedGear,
  type ToastMessage,
  type VideoQualityMode,
} from '../types/app';
import type {
  ActiveRobotMode,
  BatteryStateMsg,
  BlockedDirection,
  BuzzerMsg,
  CompressedImageMsg,
  FollowStatusTelemetry,
  GimbalMsg,
  ImuMsg,
  JointStateMsg,
  LaserScanMsg,
  ListMapsRequest,
  ListMapsResponse,
  MotionPrimitiveFeedback,
  MotionPrimitiveGoal,
  MotionPrimitiveResult,
  NavStatusTelemetry,
  NavWaypoint,
  OccupancyGridMsg,
  OdometryMsg,
  PathMsg,
  PointCloud2Msg,
  RobotMode,
  SerializePoseGraphRequest,
  SerializePoseGraphResponse,
  SetBoolRequest,
  SetBoolResponse,
  SetModeRequest,
  SetModeResponse,
  StringMsg,
  SystemHealthTelemetry,
  TFMessage,
  TriggerResponse,
} from '../types/ros';
import { RosbridgeClient, type SubscribeOptions } from '../ros/rosbridgeClient';
import { SafetyController } from '../ros/safetyController';
import { ACTIONS, ROS_PARAMETER_TYPE, SERVICES, TOPICS } from '../ros/topics';
import {
  DEFAULT_BASE_FROM_IMU,
  computeBodyAttitude,
  normalizeQuaternion,
  yawFromQuat,
} from '../utils/attitude';
import { evaluateBattery } from '../utils/battery';
import { processLaserScan } from '../utils/lidar';
import {
  buildGoalPoseMsg,
  buildInitialPoseMsg,
  isNavStateActive,
  serializeNavCommand,
} from '../utils/mapCoords';
import { occupancyGridToDataUri } from '../utils/occupancyPng';
import { decodePointCloud2 } from '../utils/pointCloud3d';

const STORAGE_KEY_PRESETS = 'mentorpi_remote_presets_v1';
const STORAGE_KEY_WAYPOINTS = 'mentorpi_remote_waypoints_v1';

export const DEFAULT_PRESETS: ConnectionPreset[] = [
  { id: 'pi-wlan0', name: 'Pi 无线 (wlan0)', host: '192.168.8.117', port: 9090 },
  { id: 'pi-eth0', name: 'Pi 有线 (eth0)', host: '192.168.8.116', port: 9090 },
  { id: 'pi-mdns', name: 'Pi mDNS', host: 'raspberrypi5.local', port: 9090 },
];

/**
 * Migrate untouched legacy default Pi DHCP preset IPs (eth0 .117 -> .116, wlan0 .118 -> .117)
 * while preserving all custom user presets and manually edited hosts.
 */
export function migrateLegacyPresets(presets: ConnectionPreset[]): {
  presets: ConnectionPreset[];
  migrated: boolean;
} {
  let migrated = false;
  const next = presets.map((p) => {
    if (p.id === 'pi-eth0' && p.host === '192.168.8.117') {
      migrated = true;
      return { ...p, host: '192.168.8.116' };
    }
    if (p.id === 'pi-wlan0' && p.host === '192.168.8.118') {
      migrated = true;
      return { ...p, host: '192.168.8.117' };
    }
    return p;
  });
  return { presets: next, migrated };
}

const VALID_MODES = new Set<RobotMode>([
  'idle',
  'slam_2d',
  'slam_3d',
  'loc_2d',
  'loc_3d',
  'follow',
  'unknown',
]);

const MAP_MODES = new Set<RobotMode>(['slam_2d', 'loc_2d', 'slam_3d', 'loc_3d']);

const VALID_BLOCKED_DIRS = new Set<BlockedDirection>([
  'front',
  'front_low',
  'back',
  'left',
  'right',
]);

const PIP_CYCLE_ORDER: PipContentMode[] = ['secondary_cam', 'lidar', 'attitude', 'hidden'];
const MAP_NAME_REGEX = /^[A-Za-z0-9_-]{1,64}$/;
const GIMBAL_MIN_DEG = 0;
const GIMBAL_MAX_DEG = 180;
const GIMBAL_CENTER_DEG = 90;
const GIMBAL_THROTTLE_MS = 50; // ~20 Hz
const GIMBAL_ECHO_SUPPRESS_MS = 250;
const TOAST_DURATION_MS = 3000;
const RAD_TO_DEG = 180 / Math.PI;

interface SetParametersRequest {
  parameters: Array<{
    name: string;
    value: {
      type: number;
      bool_value: boolean;
    };
  }>;
}

interface SetParametersResponse {
  results?: Array<{
    successful: boolean;
    reason?: string;
  }>;
}

interface ActiveSub {
  key: string;
  unsub: () => void;
}

interface DesiredSub {
  key: string;
  topic: string;
  type: string;
  options?: SubscribeOptions;
  handler: (msg: unknown) => void;
}

function clamp(v: number, lo: number, hi: number): number {
  if (!Number.isFinite(v)) {
    return lo;
  }
  return Math.max(lo, Math.min(hi, v));
}

function stripLeadingSlash(frameId: string): string {
  return frameId.replace(/^\/+/, '');
}

function parseBlockedDirections(raw: string): BlockedDirection[] {
  if (!raw || !raw.trim()) {
    return [];
  }
  const result: BlockedDirection[] = [];
  for (const part of raw.split(',')) {
    const trimmed = part.trim() as BlockedDirection;
    if (VALID_BLOCKED_DIRS.has(trimmed) && !result.includes(trimmed)) {
      result.push(trimmed);
    }
  }
  return result;
}

function buildImageDataUri(msg: CompressedImageMsg): string | null {
  if (!msg || typeof msg.data !== 'string' || msg.data.length === 0) {
    return null;
  }
  if (msg.data.startsWith('data:')) {
    return msg.data;
  }
  const mime =
    typeof msg.format === 'string' && msg.format.toLowerCase().includes('png')
      ? 'image/png'
      : 'image/jpeg';
  return `data:${mime};base64,${msg.data}`;
}

class FpsTracker {
  private timestamps: number[] = [];

  public tick(now: number): number {
    this.timestamps.push(now);
    const cutoff = now - 2000;
    while (this.timestamps.length > 0 && this.timestamps[0] < cutoff) {
      this.timestamps.shift();
    }
    if (this.timestamps.length < 2) {
      return 0;
    }
    const spanMs = this.timestamps[this.timestamps.length - 1] - this.timestamps[0];
    if (spanMs <= 0) {
      return 0;
    }
    const fps = ((this.timestamps.length - 1) * 1000) / spanMs;
    return Math.round(Math.min(60, fps) * 10) / 10;
  }

  public reset(): void {
    this.timestamps = [];
  }
}

async function persistPresets(presets: ConnectionPreset[], activePresetId: string): Promise<void> {
  try {
    await AsyncStorage.setItem(
      STORAGE_KEY_PRESETS,
      JSON.stringify({ presets, activePresetId }),
    );
  } catch {
    // Storage failures should never crash remote driving
  }
}

async function persistWaypoints(waypoints: NavWaypoint[]): Promise<void> {
  try {
    await AsyncStorage.setItem(STORAGE_KEY_WAYPOINTS, JSON.stringify({ waypoints }));
  } catch {
    // Storage failures should never crash remote driving
  }
}

function sanitizeWaypoints(raw: unknown): NavWaypoint[] {
  if (!Array.isArray(raw)) {
    return [];
  }
  const out: NavWaypoint[] = [];
  for (const item of raw) {
    if (!item || typeof item !== 'object') continue;
    const wp = item as Record<string, unknown>;
    if (
      typeof wp.id === 'string' &&
      wp.id.trim().length > 0 &&
      typeof wp.name === 'string' &&
      wp.name.trim().length > 0 &&
      typeof wp.x === 'number' &&
      Number.isFinite(wp.x) &&
      typeof wp.y === 'number' &&
      Number.isFinite(wp.y) &&
      typeof wp.yaw === 'number' &&
      Number.isFinite(wp.yaw)
    ) {
      out.push({
        id: wp.id,
        name: wp.name,
        x: wp.x,
        y: wp.y,
        yaw: wp.yaw,
        created_at:
          typeof wp.created_at === 'number' && Number.isFinite(wp.created_at)
            ? wp.created_at
            : undefined,
      });
    }
  }
  return out;
}

// ---- Runtime controllers & subscription bookkeeping ----

const activeSubs = new Map<string, ActiveSub>();
const geminiFps = new FpsTracker();
const monoFps = new FpsTracker();
const pointCloudFps = new FpsTracker();

const POINTCLOUD_VIEWER_FALLBACK_MS = 2500;
const EMPTY_CAMERA_FRAME: CameraFrameState = { uri: null, fps: 0, updatedAt: null };
const EMPTY_MAP2D_STATE: Map2DState = {
  imageUri: null,
  info: null,
  sourceTopic: null,
  updatedAt: null,
};
const EMPTY_POINTCLOUD_STATE: PointCloud3DState = {
  points: [],
  totalPoints: 0,
  sourceTopic: null,
  frameId: null,
  hasRgb: false,
  fps: 0,
  updatedAt: null,
};

function createEmptyLidarState(): LidarState {
  return {
    points: [],
    sectors: { front: Infinity, back: Infinity, left: Infinity, right: Infinity },
    rangeMax: 12,
    updatedAt: null,
  };
}

let pointCloudAutoFallbackToRaw = false;
let pointCloudViewerReceived = false;
let pointCloudFallbackTimer: ReturnType<typeof setTimeout> | null = null;
let manualOverrideCancelSent = false;
let mapSubEpoch = 0;

function clearPointCloudFallbackTimer(): void {
  if (pointCloudFallbackTimer !== null) {
    clearTimeout(pointCloudFallbackTimer);
    pointCloudFallbackTimer = null;
  }
}

function resetPointCloudFallback(): void {
  clearPointCloudFallbackTimer();
  pointCloudAutoFallbackToRaw = false;
  pointCloudViewerReceived = false;
  pointCloudFps.reset();
}

let toastCounter = 1;
let toastTimer: ReturnType<typeof setTimeout> | null = null;

// Desired gimbal state & throttle timer for smooth 20Hz nudging
let gimbalTargetPitch = GIMBAL_CENTER_DEG;
let gimbalTargetYaw = GIMBAL_CENTER_DEG;
let lastGimbalSendAt = 0;
let lastManualGimbalAt = 0;
let gimbalThrottleTimer: ReturnType<typeof setTimeout> | null = null;

// Late-bound store accessor initialized when create() executes
let storeGet: () => RobotStoreState;
let storeSet: (
  partial:
    | Partial<RobotStoreState>
    | ((state: RobotStoreState) => Partial<RobotStoreState>),
) => void;

function advertiseControlTopics(): void {
  rosClient.advertise(TOPICS.cmdVel.name, TOPICS.cmdVel.type);
  rosClient.advertise(TOPICS.gimbalCmd.name, TOPICS.gimbalCmd.type);
  rosClient.advertise(TOPICS.buzzer.name, TOPICS.buzzer.type);
  rosClient.advertise(TOPICS.goalPose.name, TOPICS.goalPose.type);
  rosClient.advertise(TOPICS.initialPose.name, TOPICS.initialPose.type);
  rosClient.advertise(TOPICS.navCommand.name, TOPICS.navCommand.type);
}

function clearGimbalThrottleTimer(): void {
  if (gimbalThrottleTimer !== null) {
    clearTimeout(gimbalThrottleTimer);
    gimbalThrottleTimer = null;
  }
}

function flushGimbalCommand(): void {
  clearGimbalThrottleTimer();
  lastGimbalSendAt = Date.now();
  const payload: GimbalMsg = {
    pitch: Math.round(gimbalTargetPitch * 10) / 10,
    yaw: Math.round(gimbalTargetYaw * 10) / 10,
  };
  rosClient.publish(TOPICS.gimbalCmd.name, payload, TOPICS.gimbalCmd.type);
}

function buildModeTransitionPatch(
  prevMode: RobotMode,
  nextMode: RobotMode,
): Partial<RobotStoreState> {
  const patch: Partial<RobotStoreState> = { currentMode: nextMode };
  const enteringIdleOrFollow = nextMode === 'idle' || nextMode === 'follow';
  const switchingBetweenMapModes = MAP_MODES.has(prevMode) && prevMode !== nextMode;

  // Do NOT clear map2d/mapToOdom on idle|follow|unknown -> MAP_MODES: a latched /map
  // published during supervisor_node's 0.5s startup settle window must be preserved.
  if (enteringIdleOrFollow || switchingBetweenMapModes) {
    patch.mapToOdom = null;
    patch.navPath = [];
    patch.map2d = { ...EMPTY_MAP2D_STATE };
    if (MAP_MODES.has(nextMode)) {
      mapSubEpoch += 1;
    }
  }
  if (nextMode !== 'follow') {
    patch.followStatus = null;
    patch.followPaused = false;
  }
  if (prevMode === 'slam_3d' && nextMode !== 'slam_3d') {
    patch.pointCloud3d = { ...EMPTY_POINTCLOUD_STATE };
  }
  if ((prevMode === 'slam_3d') !== (nextMode === 'slam_3d')) {
    resetPointCloudFallback();
  }
  return patch;
}

function scheduleGimbalPublish(immediate = false): void {
  if (immediate) {
    flushGimbalCommand();
    return;
  }
  const elapsed = Date.now() - lastGimbalSendAt;
  if (elapsed >= GIMBAL_THROTTLE_MS) {
    flushGimbalCommand();
    return;
  }
  if (gimbalThrottleTimer === null) {
    gimbalThrottleTimer = setTimeout(() => {
      gimbalThrottleTimer = null;
      flushGimbalCommand();
    }, GIMBAL_THROTTLE_MS - elapsed);
  }
}

function clearAllSubscriptions(): void {
  for (const sub of activeSubs.values()) {
    sub.unsub();
  }
  activeSubs.clear();
  geminiFps.reset();
  monoFps.reset();
  resetPointCloudFallback();
}

function buildDesiredSubscriptions(state: RobotStoreState): Map<string, DesiredSub> {
  const desired = new Map<string, DesiredSub>();
  if (state.connectionState === 'disconnected') {
    return desired;
  }

  // ---- Always-on lightweight telemetry ----

  desired.set('modeStatus', {
    key: TOPICS.modeStatus.name,
    topic: TOPICS.modeStatus.name,
    type: TOPICS.modeStatus.type,
    handler: (raw) => {
      const msg = raw as StringMsg;
      const mode = (typeof msg?.data === 'string' ? msg.data.trim() : 'unknown') as RobotMode;
      const normalized: RobotMode = VALID_MODES.has(mode) ? mode : 'unknown';
      const prev = storeGet().currentMode;
      if (normalized !== prev) {
        storeSet(buildModeTransitionPatch(prev, normalized));
        reconcileSubscriptions();
      }
    },
  });

  desired.set('battery', {
    key: `${TOPICS.battery.name}:500`,
    topic: TOPICS.battery.name,
    type: TOPICS.battery.type,
    options: { throttle_rate: 500, queue_length: 1 },
    handler: (raw) => {
      const msg = raw as BatteryStateMsg;
      if (!msg || typeof msg !== 'object') return;
      storeSet({ battery: evaluateBattery(msg) });
    },
  });

  desired.set('guardBlocked', {
    key: TOPICS.guardBlocked.name,
    topic: TOPICS.guardBlocked.name,
    type: TOPICS.guardBlocked.type,
    handler: (raw) => {
      const msg = raw as StringMsg;
      storeSet({
        blockedDirections: parseBlockedDirections(typeof msg?.data === 'string' ? msg.data : ''),
      });
    },
  });

  desired.set('odometry', {
    key: `${TOPICS.odometryFiltered.name}:100`,
    topic: TOPICS.odometryFiltered.name,
    type: TOPICS.odometryFiltered.type,
    options: { throttle_rate: 100, queue_length: 1 },
    handler: (raw) => {
      const msg = raw as OdometryMsg;
      const pose = msg?.pose?.pose;
      const twist = msg?.twist?.twist;
      if (!pose || !twist) return;
      storeSet({
        velocity: {
          vx: Number.isFinite(twist.linear?.x) ? twist.linear.x : 0,
          vy: Number.isFinite(twist.linear?.y) ? twist.linear.y : 0,
          wz: Number.isFinite(twist.angular?.z) ? twist.angular.z : 0,
          pose: {
            x: Number.isFinite(pose.position?.x) ? pose.position.x : 0,
            y: Number.isFinite(pose.position?.y) ? pose.position.y : 0,
            yaw: yawFromQuat(pose.orientation),
          },
          updatedAt: Date.now(),
        },
      });
    },
  });

  desired.set('tfStatic', {
    key: TOPICS.tfStatic.name,
    topic: TOPICS.tfStatic.name,
    type: TOPICS.tfStatic.type,
    handler: (raw) => {
      const msg = raw as TFMessage;
      if (!Array.isArray(msg?.transforms)) return;
      const mounting = msg.transforms.find(
        (tf) =>
          stripLeadingSlash(tf.header?.frame_id ?? '') === 'base_link' &&
          stripLeadingSlash(tf.child_frame_id ?? '') === 'imu_link',
      );
      if (!mounting?.transform?.rotation) return;
      const normalized = normalizeQuaternion(mounting.transform.rotation);
      if (!normalized) return;
      storeSet((s) => ({
        baseFromImuQuat: normalized,
        attitude: {
          ...s.attitude,
          source: 'tf_static',
        },
      }));
    },
  });

  desired.set('gimbalJointStates', {
    key: `${TOPICS.gimbalJointStates.name}:100`,
    topic: TOPICS.gimbalJointStates.name,
    type: TOPICS.gimbalJointStates.type,
    options: { throttle_rate: 100, queue_length: 1 },
    handler: (raw) => {
      // Avoid overwriting smooth local drag state while a manual command is in flight.
      if (Date.now() - lastManualGimbalAt < GIMBAL_ECHO_SUPPRESS_MS) {
        return;
      }
      const msg = raw as JointStateMsg;
      if (!Array.isArray(msg?.name) || !Array.isArray(msg?.position)) return;
      let nextPitch = storeGet().gimbal.pitchDeg;
      let nextYaw = storeGet().gimbal.yawDeg;
      let changed = false;

      for (let i = 0; i < msg.name.length && i < msg.position.length; i++) {
        const rad = msg.position[i];
        if (!Number.isFinite(rad)) continue;
        if (msg.name[i] === 'gimbal_yaw_joint') {
          nextYaw = clamp(GIMBAL_CENTER_DEG + rad * RAD_TO_DEG, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
          changed = true;
        } else if (msg.name[i] === 'gimbal_pitch_joint') {
          nextPitch = clamp(GIMBAL_CENTER_DEG + rad * RAD_TO_DEG, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
          changed = true;
        }
      }

      if (changed) {
        gimbalTargetPitch = nextPitch;
        gimbalTargetYaw = nextYaw;
        storeSet({
          gimbal: {
            pitchDeg: Math.round(nextPitch * 10) / 10,
            yawDeg: Math.round(nextYaw * 10) / 10,
            updatedAt: Date.now(),
          },
        });
      }
    },
  });

  desired.set('systemHealth', {
    key: `${TOPICS.systemHealth.name}:1000`,
    topic: TOPICS.systemHealth.name,
    type: TOPICS.systemHealth.type,
    options: { throttle_rate: 1000, queue_length: 1 },
    handler: (raw) => {
      const msg = raw as StringMsg;
      if (typeof msg?.data !== 'string' || !msg.data) return;
      try {
        const parsed = JSON.parse(msg.data) as SystemHealthTelemetry;
        if (parsed && typeof parsed === 'object') {
          storeSet({
            systemHealth: {
              ...parsed,
              receivedAt: Date.now(),
            },
          });
        }
      } catch {
        // Ignore malformed JSON payloads
      }
    },
  });

  desired.set('navStatus', {
    key: TOPICS.navStatus.name,
    topic: TOPICS.navStatus.name,
    type: TOPICS.navStatus.type,
    options: { queue_length: 1 },
    handler: (raw) => {
      const msg = raw as StringMsg;
      if (typeof msg?.data !== 'string' || !msg.data) return;
      try {
        const parsed = JSON.parse(msg.data) as NavStatusTelemetry;
        if (!parsed || typeof parsed.state !== 'string') return;
        const prevState = storeGet().navStatus?.state;
        const wasActive = isNavStateActive(prevState);
        const nowActive = isNavStateActive(parsed.state);
        if (!nowActive) {
          manualOverrideCancelSent = false;
        }
        const patch: Partial<RobotStoreState> = {
          navStatus: {
            ...parsed,
            receivedAt: Date.now(),
          },
        };
        if (wasActive && !nowActive) {
          patch.navPath = [];
        }
        storeSet(patch);

        if (wasActive !== nowActive) {
          reconcileSubscriptions();
        }
        if (wasActive && parsed.state === 'succeeded') {
          storeGet().showToast(
            parsed.goal_name ? `已到达 ${parsed.goal_name}` : '导航已到达目标',
            'success',
          );
        } else if (wasActive && parsed.state === 'failed') {
          storeGet().showToast(parsed.message || '导航失败', 'error');
        }
      } catch {
        // Ignore malformed JSON payloads
      }
    },
  });

  desired.set('navWaypoints', {
    key: TOPICS.navWaypoints.name,
    topic: TOPICS.navWaypoints.name,
    type: TOPICS.navWaypoints.type,
    options: { queue_length: 1 },
    handler: (raw) => {
      const msg = raw as StringMsg;
      if (typeof msg?.data !== 'string' || !msg.data) return;
      try {
        const parsed = JSON.parse(msg.data) as { waypoints?: unknown };
        if (!parsed || !Array.isArray(parsed.waypoints)) return;
        const incoming = sanitizeWaypoints(parsed.waypoints);
        const validIds = new Set(incoming.map((w) => w.id));
        const curQueue = storeGet().routeQueueIds;
        const nextQueue = curQueue.filter((id) => validIds.has(id));
        storeSet({
          waypoints: incoming,
          waypointsSyncedFromRobot: true,
          routeQueueIds: nextQueue,
        });
        void persistWaypoints(incoming);
      } catch {
        // Ignore malformed JSON payloads
      }
    },
  });

  // ---- Lazy high-bandwidth / mode-conditional streams ----

  const needGemini =
    state.mainViewport === 'gemini' ||
    (state.pipMode === 'secondary_cam' && state.mainViewport === 'mono');

  if (needGemini) {
    const endpoint = state.videoQuality === 'eco' ? TOPICS.geminiEco : TOPICS.geminiSmooth;
    const throttleRate = state.videoQuality === 'eco' ? 0 : 150;
    desired.set('gemini', {
      key: `${endpoint.name}:${throttleRate}`,
      topic: endpoint.name,
      type: endpoint.type,
      options: { throttle_rate: throttleRate, queue_length: 1 },
      handler: (raw) => {
        const uri = buildImageDataUri(raw as CompressedImageMsg);
        if (!uri) return;
        const now = Date.now();
        storeSet({
          geminiFrame: {
            uri,
            fps: geminiFps.tick(now),
            updatedAt: now,
          },
        });
      },
    });
  }

  // Mono is shown as main viewport OR as secondary PiP whenever main is not mono.
  const needMono = state.mainViewport === 'mono' || state.pipMode === 'secondary_cam';

  if (needMono) {
    const endpoint = state.videoQuality === 'eco' ? TOPICS.monoEco : TOPICS.monoSmooth;
    const throttleRate = state.videoQuality === 'eco' ? 0 : 150;
    desired.set('mono', {
      key: `${endpoint.name}:${throttleRate}`,
      topic: endpoint.name,
      type: endpoint.type,
      options: { throttle_rate: throttleRate, queue_length: 1 },
      handler: (raw) => {
        const uri = buildImageDataUri(raw as CompressedImageMsg);
        if (!uri) return;
        const now = Date.now();
        storeSet({
          monoFrame: {
            uri,
            fps: monoFps.tick(now),
            updatedAt: now,
          },
        });
      },
    });
  }

  const needLidar =
    state.mainViewport === 'lidar' ||
    state.mainViewport === 'map2d' ||
    state.mainViewport === 'pointcloud3d' ||
    state.pipMode === 'lidar';

  if (needLidar) {
    desired.set('scan', {
      key: `${TOPICS.scan.name}:120`,
      topic: TOPICS.scan.name,
      type: TOPICS.scan.type,
      options: { throttle_rate: 120, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as LaserScanMsg;
        if (!msg || !Array.isArray(msg.ranges)) return;
        storeSet({ lidar: processLaserScan(msg) });
      },
    });
  }

  if (state.mainViewport === 'pointcloud3d') {
    // Only slam_3d launches point_cloud_xyzrgb (/rtabmap/cloud); loc_3d omits
    // it to save CPU, so loc_3d auto mode should use live /viewer/points_3d.
    const hasRtabmapCloud = state.currentMode === 'slam_3d';
    let endpoint: (typeof TOPICS)[keyof typeof TOPICS];
    let throttleRate: number;

    if (
      state.pointCloudSource === 'rtabmap' ||
      (state.pointCloudSource === 'auto' && hasRtabmapCloud)
    ) {
      endpoint = TOPICS.rtabmapCloud;
      throttleRate = 400;
    } else if (state.pointCloudSource === 'raw_depth' || pointCloudAutoFallbackToRaw) {
      endpoint = TOPICS.depthPoints;
      throttleRate = 2500;
    } else {
      endpoint = TOPICS.viewerPoints3d;
      throttleRate = 300;
    }

    desired.set('pointcloud3d', {
      key: `${endpoint.name}:${throttleRate}`,
      topic: endpoint.name,
      type: endpoint.type,
      options: { throttle_rate: throttleRate, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as PointCloud2Msg;
        if (!msg || !Array.isArray(msg.fields)) return;
        if (endpoint.name === TOPICS.viewerPoints3d.name) {
          pointCloudViewerReceived = true;
          clearPointCloudFallbackTimer();
        }
        const decoded = decodePointCloud2(msg, 2200);
        const now = Date.now();
        storeSet({
          pointCloud3d: {
            points: decoded.points,
            totalPoints: decoded.totalPoints,
            sourceTopic: endpoint.name,
            frameId: decoded.frameId,
            hasRgb: decoded.hasRgb,
            fps: pointCloudFps.tick(now),
            updatedAt: now,
          },
        });
      },
    });
  }

  const is2dMode = state.currentMode === 'slam_2d' || state.currentMode === 'loc_2d';
  const is3dMode = state.currentMode === 'slam_3d' || state.currentMode === 'loc_3d';
  const navActive = isNavStateActive(state.navStatus?.state);

  const handleOccupancyGrid = (sourceTopic: string) => (raw: unknown) => {
    const msg = raw as OccupancyGridMsg;
    if (!msg?.info) return;
    const imageUri = occupancyGridToDataUri(msg);
    if (!imageUri) return;
    storeSet({
      map2d: {
        imageUri,
        info: msg.info,
        sourceTopic,
        updatedAt: Date.now(),
      },
    });
  };

  // Dual-map subscription: rtabmap in root namespace publishes its 2D occupancy
  // grid on /map (and optionally /rtabmap/grid_map when namespaced), so keep
  // /map subscribed in BOTH 2D and 3D modes as well as whenever viewing map2d.
  const needMapTopic = is2dMode || is3dMode || state.mainViewport === 'map2d';
  const needRtabmapGridTopic = is3dMode || (state.mainViewport === 'map2d' && !is2dMode);

  if (needMapTopic) {
    desired.set('map', {
      key: `${TOPICS.map.name}:1000:${mapSubEpoch}`,
      topic: TOPICS.map.name,
      type: TOPICS.map.type,
      options: { throttle_rate: 1000, queue_length: 1 },
      handler: handleOccupancyGrid(TOPICS.map.name),
    });
  }

  if (needRtabmapGridTopic) {
    desired.set('rtabmapGridMap', {
      key: `${TOPICS.rtabmapGridMap.name}:1000:${mapSubEpoch}`,
      topic: TOPICS.rtabmapGridMap.name,
      type: TOPICS.rtabmapGridMap.type,
      options: { throttle_rate: 1000, queue_length: 1 },
      handler: handleOccupancyGrid(TOPICS.rtabmapGridMap.name),
    });
  }

  if (state.mainViewport === 'map2d' || navActive) {
    desired.set('navPlan', {
      key: `${TOPICS.navPlan.name}:250`,
      topic: TOPICS.navPlan.name,
      type: TOPICS.navPlan.type,
      options: { throttle_rate: 250, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as PathMsg;
        if (!Array.isArray(msg?.poses)) {
          storeSet({ navPath: [] });
          return;
        }
        const path = msg.poses
          .map((ps) => {
            const pos = ps?.pose?.position;
            const ori = ps?.pose?.orientation;
            if (!pos || !Number.isFinite(pos.x) || !Number.isFinite(pos.y)) {
              return null;
            }
            return {
              x: pos.x,
              y: pos.y,
              yaw: ori ? yawFromQuat(ori) : 0,
            };
          })
          .filter((p): p is { x: number; y: number; yaw: number } => p !== null);
        storeSet({ navPath: path });
      },
    });
  }

  const needTf =
    state.mainViewport === 'map2d' ||
    is2dMode ||
    is3dMode ||
    navActive ||
    (state.drawerOpen && state.drawerTab === 'nav');

  if (needTf) {
    desired.set('tf', {
      key: `${TOPICS.tf.name}:100`,
      topic: TOPICS.tf.name,
      type: TOPICS.tf.type,
      options: { throttle_rate: 100, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as TFMessage;
        if (!Array.isArray(msg?.transforms)) return;
        const tf = msg.transforms.find(
          (item) =>
            stripLeadingSlash(item.header?.frame_id ?? '') === 'map' &&
            stripLeadingSlash(item.child_frame_id ?? '') === 'odom',
        );
        if (!tf?.transform) return;
        storeSet({
          mapToOdom: {
            x: Number.isFinite(tf.transform.translation?.x) ? tf.transform.translation.x : 0,
            y: Number.isFinite(tf.transform.translation?.y) ? tf.transform.translation.y : 0,
            yaw: yawFromQuat(tf.transform.rotation),
          },
        });
      },
    });
  }

  const needImu =
    state.pipMode === 'attitude' ||
    (state.drawerOpen && state.drawerTab === 'health');

  if (needImu) {
    desired.set('imu', {
      key: `${TOPICS.imuData.name}:50`,
      topic: TOPICS.imuData.name,
      type: TOPICS.imuData.type,
      options: { throttle_rate: 50, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as ImuMsg;
        if (!msg?.orientation) return;
        if (Array.isArray(msg.orientation_covariance) && msg.orientation_covariance[0] === -1) {
          return;
        }
        const cur = storeGet();
        const rpy = computeBodyAttitude(msg.orientation, cur.baseFromImuQuat);
        if (!rpy) return;
        storeSet({
          attitude: {
            rollDeg: rpy.rollDeg,
            pitchDeg: rpy.pitchDeg,
            yawDeg: rpy.yawDeg,
            source: cur.attitude.source,
            updatedAt: Date.now(),
          },
        });
      },
    });
  }

  if (state.currentMode === 'follow') {
    desired.set('followStatus', {
      key: `${TOPICS.followStatus.name}:150`,
      topic: TOPICS.followStatus.name,
      type: TOPICS.followStatus.type,
      options: { throttle_rate: 150, queue_length: 1 },
      handler: (raw) => {
        const msg = raw as StringMsg;
        if (typeof msg?.data !== 'string' || !msg.data) return;
        try {
          const parsed = JSON.parse(msg.data) as Omit<FollowStatusTelemetry, 'receivedAt'>;
          if (!parsed || typeof parsed.state !== 'string') return;
          storeSet({
            followStatus: {
              ...parsed,
              receivedAt: Date.now(),
            },
          });
        } catch {
          // Ignore malformed JSON
        }
      },
    });
  }

  return desired;
}

function reconcileSubscriptions(): void {
  const state = storeGet();
  if (state.mainViewport !== 'pointcloud3d') {
    resetPointCloudFallback();
  }

  const desired = buildDesiredSubscriptions(state);

  // Unsubscribe channels no longer needed or whose topic/throttle changed
  for (const [channel, existing] of activeSubs.entries()) {
    const next = desired.get(channel);
    if (!next || next.key !== existing.key) {
      existing.unsub();
      activeSubs.delete(channel);
      if (channel === 'gemini') geminiFps.reset();
      if (channel === 'mono') monoFps.reset();
      if (channel === 'pointcloud3d') pointCloudFps.reset();
    }
  }

  // Subscribe newly required channels
  for (const [channel, next] of desired.entries()) {
    if (!activeSubs.has(channel)) {
      const unsub = rosClient.subscribe(next.topic, next.type, next.handler, next.options);
      activeSubs.set(channel, { key: next.key, unsub });
    }
  }

  // Manage 2.5s auto-fallback timer from /viewer/points_3d -> /camera/depth/points.
  // Only slam_3d launches /rtabmap/cloud, so loc_3d also uses /viewer/points_3d + fallback.
  const awaitingViewer3d =
    state.connectionState === 'connected' &&
    state.mainViewport === 'pointcloud3d' &&
    state.pointCloudSource === 'auto' &&
    state.currentMode !== 'slam_3d' &&
    !pointCloudAutoFallbackToRaw &&
    !pointCloudViewerReceived;

  if (awaitingViewer3d) {
    if (pointCloudFallbackTimer === null) {
      pointCloudFallbackTimer = setTimeout(() => {
        pointCloudFallbackTimer = null;
        const s = storeGet();
        if (
          s.connectionState === 'connected' &&
          s.mainViewport === 'pointcloud3d' &&
          s.pointCloudSource === 'auto' &&
          s.currentMode !== 'slam_3d' &&
          !pointCloudViewerReceived
        ) {
          pointCloudAutoFallbackToRaw = true;
          reconcileSubscriptions();
        }
      }, POINTCLOUD_VIEWER_FALLBACK_MS);
    }
  } else {
    clearPointCloudFallbackTimer();
  }
}

const rosClient = new RosbridgeClient({
  onStateChange: (connectionState, error) => {
    if (!storeSet) return;
    if (connectionState === 'reconnecting' || connectionState === 'disconnected') {
      safetyController.handleDisconnect();
      clearPointCloudFallbackTimer();
    }
    const patch: Partial<RobotStoreState> = {
      connectionState,
      lastError: error ?? null,
    };
    if (connectionState !== 'connected') {
      patch.rttMs = null;
    }
    storeSet(patch);

    if (connectionState === 'connected') {
      advertiseControlTopics();
      reconcileSubscriptions();
    } else if (connectionState === 'disconnected') {
      clearAllSubscriptions();
    }
  },
  onHeartbeat: ({ rttMs, obstacleGuardEnabled }) => {
    if (!storeSet) return;
    const patch: Partial<RobotStoreState> = { rttMs };
    if (obstacleGuardEnabled !== undefined) {
      patch.obstacleGuardEnabled = obstacleGuardEnabled;
    }
    storeSet(patch);
  },
});

const safetyController = new SafetyController({
  publishTwist: (twist) => {
    rosClient.publish(TOPICS.cmdVel.name, twist, TOPICS.cmdVel.type);
  },
  onEStopChange: (locked) => {
    storeSet?.({ eStopLocked: locked });
  },
  onMotionStop: async () => {
    if (!rosClient.isConnected()) return;
    await rosClient.callService<Record<string, never>, TriggerResponse>(
      SERVICES.motionStop.name,
      SERVICES.motionStop.type,
      {},
      3000,
    );
  },
  onPauseFollow: async () => {
    if (!rosClient.isConnected()) return;
    const res = await rosClient.callService<SetBoolRequest, SetBoolResponse>(
      SERVICES.followEnable.name,
      SERVICES.followEnable.type,
      { data: false },
      3000,
    );
    if (res?.success) {
      storeSet?.({ followPaused: true });
    }
  },
  isFollowMode: () => storeGet?.().currentMode === 'follow',
  onNavCancel: async () => {
    if (!rosClient.isConnected()) return;
    await rosClient.callService<Record<string, never>, TriggerResponse>(
      SERVICES.navCancel.name,
      SERVICES.navCancel.type,
      {},
      3000,
    );
    storeSet?.({ navPath: [] });
  },
  isNavActive: () => isNavStateActive(storeGet?.().navStatus?.state),
  maxLinear: SPEED_GEARS.mid.linear,
  maxAngular: SPEED_GEARS.mid.angular,
});

// ---- Zustand Store ----

export const useRobotStore = create<RobotStoreState>((set, get) => {
  storeGet = get;
  storeSet = set;

  const showToastInternal = (text: string, level: ToastMessage['level'] = 'info') => {
    const id = toastCounter++;
    if (toastTimer !== null) {
      clearTimeout(toastTimer);
    }
    set({ toast: { id, text, level } });
    toastTimer = setTimeout(() => {
      toastTimer = null;
      if (get().toast?.id === id) {
        set({ toast: null });
      }
    }, TOAST_DURATION_MS);
  };

  return {
    // Connection
    connectionState: 'disconnected',
    lastError: null,
    rttMs: null,
    presets: DEFAULT_PRESETS,
    activePresetId: DEFAULT_PRESETS[0].id,

    // UI & Viewport configuration
    mainViewport: 'gemini',
    pipMode: 'secondary_cam',
    videoQuality: 'eco',
    speedGear: 'mid',
    rightStickGimbal: false,
    drawerOpen: false,
    drawerTab: 'modes',

    // Safety
    eStopLocked: false,
    obstacleGuardEnabled: null,
    blockedDirections: [],

    // Mode & Maps
    currentMode: 'unknown',
    modeSwitching: false,
    maps2d: [],
    maps3d: [],
    mapsLoading: false,
    slam3dLoadAllNodes: false,

    // Telemetry
    battery: {
      voltage: null,
      present: false,
      percentage: null,
      state: 'unknown',
      updatedAt: null,
    },
    attitude: {
      rollDeg: 0,
      pitchDeg: 0,
      yawDeg: 0,
      source: 'default_calibrated',
      updatedAt: null,
    },
    baseFromImuQuat: { ...DEFAULT_BASE_FROM_IMU },
    velocity: {
      vx: 0,
      vy: 0,
      wz: 0,
      pose: { x: 0, y: 0, yaw: 0 },
      updatedAt: null,
    },
    mapToOdom: null,
    gimbal: {
      pitchDeg: GIMBAL_CENTER_DEG,
      yawDeg: GIMBAL_CENTER_DEG,
      updatedAt: null,
    },
    followStatus: null,
    followPaused: false,
    systemHealth: null,

    // Visual feeds
    geminiFrame: { uri: null, fps: 0, updatedAt: null },
    monoFrame: { uri: null, fps: 0, updatedAt: null },
    lidar: {
      points: [],
      sectors: { front: Infinity, back: Infinity, left: Infinity, right: Infinity },
      rangeMax: 12,
      updatedAt: null,
    },
    map2d: {
      imageUri: null,
      info: null,
      sourceTopic: null,
      updatedAt: null,
    },
    pointCloud3d: { ...EMPTY_POINTCLOUD_STATE },
    pointCloudSource: 'auto',

    // Motion primitives
    activePrimitive: null,

    // Navigation & Map Waypoints
    navStatus: null,
    navPath: [],
    waypoints: [],
    waypointsSyncedFromRobot: false,
    routeQueueIds: [],
    routeLoop: false,

    // Toast
    toast: null,

    // ---- Actions — Connection ----

    hydratePresets: async () => {
      try {
        const raw = await AsyncStorage.getItem(STORAGE_KEY_PRESETS);
        if (raw) {
          const parsed = JSON.parse(raw) as {
            presets?: ConnectionPreset[];
            activePresetId?: string;
          };
          if (Array.isArray(parsed?.presets) && parsed.presets.length > 0) {
            const valid = parsed.presets.filter(
              (p) =>
                p &&
                typeof p.id === 'string' &&
                typeof p.name === 'string' &&
                typeof p.host === 'string' &&
                typeof p.port === 'number' &&
                Number.isFinite(p.port),
            );
            if (valid.length > 0) {
              const { presets: migratedPresets, migrated } = migrateLegacyPresets(valid);
              const activeId = migratedPresets.some((p) => p.id === parsed.activePresetId)
                ? (parsed.activePresetId as string)
                : migratedPresets[0].id;
              set({ presets: migratedPresets, activePresetId: activeId });
              if (migrated) {
                void persistPresets(migratedPresets, activeId);
              }
            }
          }
        }
      } catch {
        // Ignore storage errors and keep defaults
      }

      try {
        const rawWp = await AsyncStorage.getItem(STORAGE_KEY_WAYPOINTS);
        if (!rawWp || get().waypointsSyncedFromRobot) return;
        const parsedWp = JSON.parse(rawWp) as { waypoints?: unknown };
        const loaded = sanitizeWaypoints(parsedWp?.waypoints ?? parsedWp);
        if (loaded.length > 0 && !get().waypointsSyncedFromRobot) {
          set({ waypoints: loaded });
        }
      } catch {
        // Ignore waypoint cache errors
      }
    },

    connectToPreset: (presetId?: string) => {
      const state = get();
      const targetId = presetId ?? state.activePresetId;
      const preset = state.presets.find((p) => p.id === targetId) ?? state.presets[0];
      if (!preset) {
        showToastInternal('没有可用的连接配置', 'error');
        return;
      }

      if (preset.id !== state.activePresetId) {
        set({ activePresetId: preset.id });
        void persistPresets(state.presets, preset.id);
      }

      // Stop any active driving and clear stale telemetry before switching hosts
      safetyController.handleDisconnect();
      clearGimbalThrottleTimer();
      resetPointCloudFallback();
      manualOverrideCancelSent = false;
      set({
        lastError: null,
        rttMs: null,
        currentMode: 'unknown',
        eStopLocked: safetyController.isEStopLocked(),
        obstacleGuardEnabled: null,
        systemHealth: null,
        blockedDirections: [],
        followStatus: null,
        followPaused: false,
        mapToOdom: null,
        geminiFrame: { ...EMPTY_CAMERA_FRAME },
        monoFrame: { ...EMPTY_CAMERA_FRAME },
        lidar: createEmptyLidarState(),
        map2d: { ...EMPTY_MAP2D_STATE },
        pointCloud3d: { ...EMPTY_POINTCLOUD_STATE },
        activePrimitive: null,
        navStatus: null,
        navPath: [],
        waypointsSyncedFromRobot: false,
      });

      const url = `ws://${preset.host}:${preset.port}`;
      rosClient.connect(url);
      reconcileSubscriptions();
    },

    disconnect: () => {
      safetyController.handleDisconnect();
      clearGimbalThrottleTimer();
      clearAllSubscriptions();
      rosClient.disconnect();
      manualOverrideCancelSent = false;
      set({
        rttMs: null,
        currentMode: 'unknown',
        eStopLocked: safetyController.isEStopLocked(),
        obstacleGuardEnabled: null,
        systemHealth: null,
        blockedDirections: [],
        followStatus: null,
        followPaused: false,
        mapToOdom: null,
        geminiFrame: { ...EMPTY_CAMERA_FRAME },
        monoFrame: { ...EMPTY_CAMERA_FRAME },
        lidar: createEmptyLidarState(),
        map2d: { ...EMPTY_MAP2D_STATE },
        pointCloud3d: { ...EMPTY_POINTCLOUD_STATE },
        activePrimitive: null,
        navStatus: null,
        navPath: [],
        waypointsSyncedFromRobot: false,
      });
    },

    addPreset: (presetInput) => {
      const name = presetInput.name.trim();
      const host = presetInput.host.trim();
      const port = Number.isFinite(presetInput.port) && presetInput.port > 0 ? presetInput.port : 9090;
      if (!name || !host) {
        showToastInternal('请填写名称与主机地址', 'warn');
        return;
      }
      const newPreset: ConnectionPreset = {
        id: `preset_${Date.now()}_${Math.random().toString(36).slice(2, 6)}`,
        name,
        host,
        port,
      };
      const nextPresets = [...get().presets, newPreset];
      set({ presets: nextPresets });
      void persistPresets(nextPresets, get().activePresetId);
      showToastInternal(`已保存连接: ${name}`, 'success');
    },

    updatePreset: (preset) => {
      const nextPresets = get().presets.map((p) => (p.id === preset.id ? preset : p));
      set({ presets: nextPresets });
      void persistPresets(nextPresets, get().activePresetId);
    },

    deletePreset: (presetId) => {
      const state = get();
      if (state.presets.length <= 1) {
        showToastInternal('至少保留一个连接配置', 'warn');
        return;
      }
      const nextPresets = state.presets.filter((p) => p.id !== presetId);
      const nextActiveId =
        state.activePresetId === presetId ? nextPresets[0].id : state.activePresetId;
      set({ presets: nextPresets, activePresetId: nextActiveId });
      void persistPresets(nextPresets, nextActiveId);
    },

    // ---- Actions — UI ----

    setMainViewport: (mode: MainViewportMode) => {
      set({ mainViewport: mode });
      reconcileSubscriptions();
    },

    setPipMode: (mode: PipContentMode) => {
      set({ pipMode: mode });
      reconcileSubscriptions();
    },

    cyclePipMode: () => {
      const cur = get().pipMode;
      const idx = PIP_CYCLE_ORDER.indexOf(cur);
      const next = PIP_CYCLE_ORDER[(idx + 1) % PIP_CYCLE_ORDER.length];
      set({ pipMode: next });
      reconcileSubscriptions();
    },

    swapPipWithMain: () => {
      const { mainViewport, pipMode } = get();
      if (pipMode === 'hidden') {
        set({ pipMode: 'secondary_cam' });
      } else if (pipMode === 'attitude') {
        // Attitude has no full-screen viewport mode; cycle PiP cleanly.
        get().cyclePipMode();
        return;
      } else if (pipMode === 'secondary_cam') {
        if (mainViewport === 'gemini') {
          set({ mainViewport: 'mono' });
        } else if (mainViewport === 'mono') {
          set({ mainViewport: 'gemini' });
        } else if (mainViewport === 'lidar') {
          set({ mainViewport: 'mono', pipMode: 'lidar' });
        } else {
          set({ mainViewport: 'mono' });
        }
      } else if (pipMode === 'lidar') {
        if (mainViewport === 'gemini' || mainViewport === 'mono') {
          set({ mainViewport: 'lidar', pipMode: 'secondary_cam' });
        } else if (mainViewport === 'map2d' || mainViewport === 'pointcloud3d') {
          set({ mainViewport: 'lidar' });
        } else {
          set({ mainViewport: 'gemini', pipMode: 'lidar' });
        }
      }
      reconcileSubscriptions();
    },

    setVideoQuality: (quality: VideoQualityMode) => {
      set({ videoQuality: quality });
      reconcileSubscriptions();
    },

    setPointCloudSource: (source: PointCloudSourceMode) => {
      resetPointCloudFallback();
      set({
        pointCloudSource: source,
        pointCloud3d: { ...EMPTY_POINTCLOUD_STATE },
      });
      reconcileSubscriptions();
    },

    setSpeedGear: (gear: SpeedGear) => {
      const limits = SPEED_GEARS[gear];
      safetyController.setSpeedLimits(limits.linear, limits.angular);
      set({ speedGear: gear });
    },

    setRightStickGimbal: (enabled: boolean) => {
      if (enabled) {
        // Prevent lingering chassis yaw when switching right stick to gimbal
        safetyController.releaseRight();
      }
      set({ rightStickGimbal: enabled });
    },

    openDrawer: (tab?: DrawerTab) => {
      set((s) => ({ drawerOpen: true, drawerTab: tab ?? s.drawerTab }));
      reconcileSubscriptions();
    },

    closeDrawer: () => {
      set({ drawerOpen: false });
      reconcileSubscriptions();
    },

    setDrawerTab: (tab: DrawerTab) => {
      set({ drawerTab: tab });
      reconcileSubscriptions();
    },

    setSlam3dLoadAllNodes: (enabled: boolean) => {
      set({ slam3dLoadAllNodes: enabled });
    },

    showToast: (text, level = 'info') => {
      showToastInternal(text, level);
    },

    clearToast: () => {
      if (toastTimer !== null) {
        clearTimeout(toastTimer);
        toastTimer = null;
      }
      set({ toast: null });
    },

    // ---- Actions — Driving & Safety ----

    setChassisInput: (vxNorm, vyNorm, wzNorm) => {
      const hasInput =
        Math.abs(vxNorm) > 1e-4 || Math.abs(vyNorm) > 1e-4 || Math.abs(wzNorm) > 1e-4;
      const state = get();
      if (
        hasInput &&
        !state.eStopLocked &&
        isNavStateActive(state.navStatus?.state) &&
        !manualOverrideCancelSent
      ) {
        manualOverrideCancelSent = true;
        set({ navPath: [] });
        if (rosClient.isConnected()) {
          const data = serializeNavCommand({ cmd: 'manual_override' });
          rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
        }
        showToastInternal('已切换手动接管，取消自动导航', 'info');
      }
      safetyController.setInput(vxNorm, vyNorm, wzNorm);
    },

    releaseChassisLeft: () => {
      safetyController.releaseLeft();
    },

    releaseChassisRight: () => {
      safetyController.releaseRight();
    },

    triggerEStop: async () => {
      await safetyController.triggerEStop();
      showToastInternal('急停已触发并锁定', 'warn');
    },

    unlockEStop: () => {
      safetyController.unlockEStop();
      showToastInternal('急停锁定已解除', 'info');
    },

    handleAppBackground: () => {
      safetyController.handleBackground();
    },

    // ---- Actions — Gimbal & Buzzer ----

    setGimbalAngles: (pitchDeg, yawDeg) => {
      const pitch = clamp(pitchDeg, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
      const yaw = clamp(yawDeg, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
      gimbalTargetPitch = pitch;
      gimbalTargetYaw = yaw;
      lastManualGimbalAt = Date.now();

      set({
        gimbal: {
          pitchDeg: Math.round(pitch * 10) / 10,
          yawDeg: Math.round(yaw * 10) / 10,
          updatedAt: lastManualGimbalAt,
        },
      });
      scheduleGimbalPublish(false);
    },

    nudgeGimbal: (deltaPitchDeg, deltaYawDeg) => {
      const nextPitch = clamp(gimbalTargetPitch + deltaPitchDeg, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
      const nextYaw = clamp(gimbalTargetYaw + deltaYawDeg, GIMBAL_MIN_DEG, GIMBAL_MAX_DEG);
      get().setGimbalAngles(nextPitch, nextYaw);
    },

    centerGimbal: () => {
      gimbalTargetPitch = GIMBAL_CENTER_DEG;
      gimbalTargetYaw = GIMBAL_CENTER_DEG;
      lastManualGimbalAt = Date.now();
      set({
        gimbal: {
          pitchDeg: GIMBAL_CENTER_DEG,
          yawDeg: GIMBAL_CENTER_DEG,
          updatedAt: lastManualGimbalAt,
        },
      });
      scheduleGimbalPublish(true);
    },

    ringBuzzer: () => {
      const msg: BuzzerMsg = {
        freq: 1900,
        on_time: 0.08,
        off_time: 0.08,
        repeat: 2,
      };
      const sent = rosClient.publish(TOPICS.buzzer.name, msg, TOPICS.buzzer.type);
      if (!sent) {
        showToastInternal('未连接到机器人', 'warn');
      }
    },

    // ---- Actions — Mode / Maps / Follow / Guard / Primitives ----

    switchMode: async (
      mode: ActiveRobotMode,
      options?: { mapFile?: string; databasePath?: string; loadAllNodes?: boolean },
    ) => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }

      const prevMode = get().currentMode;
      // rtabmap shutdown flushes DB on SD card (up to 90s grace in supervisor_node.py)
      const timeoutMs = prevMode === 'slam_3d' || prevMode === 'loc_3d' ? 100000 : 30000;

      const req: SetModeRequest = {
        mode,
        map_file: options?.mapFile ?? '',
        database_path: options?.databasePath ?? '',
        load_all_nodes:
          mode === 'slam_3d' ? (options?.loadAllNodes ?? get().slam3dLoadAllNodes) : false,
      };

      if (MAP_MODES.has(prevMode)) {
        // Clear old map/TF upfront before /mode/set spawns the new map publisher
        // (covers same-mode reloads like loc_2d map A -> loc_2d map B).
        set({
          modeSwitching: true,
          mapToOdom: null,
          navPath: [],
          map2d: { ...EMPTY_MAP2D_STATE },
        });
      } else {
        set({ modeSwitching: true });
      }
      try {
        const res = await rosClient.callService<SetModeRequest, SetModeResponse>(
          SERVICES.setMode.name,
          SERVICES.setMode.type,
          req,
          timeoutMs,
        );
        if (res?.success) {
          const reported = (res.current_mode?.trim() || mode) as RobotMode;
          const nextMode: RobotMode = VALID_MODES.has(reported) ? reported : mode;
          set(buildModeTransitionPatch(get().currentMode, nextMode));
          reconcileSubscriptions();
          showToastInternal(res.message || `已切换至 ${nextMode}`, 'success');
          return true;
        }
        showToastInternal(res?.message || '模式切换失败', 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`模式切换出错: ${message}`, 'error');
        return false;
      } finally {
        set({ modeSwitching: false });
      }
    },

    fetchMaps: async (mode: 'loc_2d' | 'loc_3d' | 'slam_3d') => {
      if (!rosClient.isConnected()) {
        return;
      }
      set({ mapsLoading: true });
      try {
        const res = await rosClient.callService<ListMapsRequest, ListMapsResponse>(
          SERVICES.listMaps.name,
          SERVICES.listMaps.type,
          { mode },
          10000,
        );
        const maps = Array.isArray(res?.maps) ? res.maps : [];
        if (mode === 'loc_2d') {
          set({ maps2d: maps });
        } else {
          set({ maps3d: maps });
        }
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`获取地图列表失败: ${message}`, 'error');
      } finally {
        set({ mapsLoading: false });
      }
    },

    saveMap2D: async (mapName: string) => {
      const trimmed = mapName.trim();
      if (!MAP_NAME_REGEX.test(trimmed)) {
        showToastInternal('地图名仅支持字母、数字、下划线和连字符', 'error');
        return false;
      }
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }

      const filename = `/home/pi/maps/${trimmed}`;
      try {
        const res = await rosClient.callService<
          SerializePoseGraphRequest,
          SerializePoseGraphResponse
        >(
          SERVICES.serializeMap.name,
          SERVICES.serializeMap.type,
          { filename },
          15000,
        );
        const ok = res?.result === undefined || res.result === 0;
        if (ok) {
          showToastInternal(`2D 地图已保存: ${trimmed}`, 'success');
          void get().fetchMaps('loc_2d');
          return true;
        }
        showToastInternal(`地图保存失败 (code=${res.result})`, 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`地图保存出错: ${message}`, 'error');
        return false;
      }
    },

    setFollowEnabled: async (enabled: boolean) => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }
      try {
        const res = await rosClient.callService<SetBoolRequest, SetBoolResponse>(
          SERVICES.followEnable.name,
          SERVICES.followEnable.type,
          { data: enabled },
          5000,
        );
        if (res?.success) {
          set({ followPaused: !enabled });
          showToastInternal(enabled ? '已恢复人体跟随' : '已暂停人体跟随', 'info');
          return true;
        }
        showToastInternal(res?.message || '跟随控制失败', 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`跟随控制出错: ${message}`, 'error');
        return false;
      }
    },

    resetFollowTarget: async () => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }
      try {
        const res = await rosClient.callService<Record<string, never>, TriggerResponse>(
          SERVICES.followReset.name,
          SERVICES.followReset.type,
          {},
          5000,
        );
        if (res?.success) {
          showToastInternal('已重置跟随目标', 'info');
          return true;
        }
        showToastInternal(res?.message || '重置目标失败', 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`重置目标出错: ${message}`, 'error');
        return false;
      }
    },

    setObstacleGuard: async (enabled: boolean) => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }
      try {
        const res = await rosClient.callService<SetParametersRequest, SetParametersResponse>(
          SERVICES.baseSetParameters.name,
          SERVICES.baseSetParameters.type,
          {
            parameters: [
              {
                name: 'obstacle_guard',
                value: {
                  type: ROS_PARAMETER_TYPE.BOOL,
                  bool_value: enabled,
                },
              },
            ],
          },
          5000,
        );
        const first = res?.results?.[0];
        if (first?.successful) {
          set({ obstacleGuardEnabled: enabled });
          showToastInternal(enabled ? '已开启激光避障兜底' : '已关闭激光避障兜底', 'info');
          return true;
        }
        showToastInternal(first?.reason || '避障参数更新失败', 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`避障参数更新出错: ${message}`, 'error');
        return false;
      }
    },

    sendMotionPrimitive: async (goal: MotionPrimitiveGoal) => {
      if (get().eStopLocked) {
        showToastInternal('急停已锁定，请先解锁', 'warn');
        return;
      }
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return;
      }
      if (get().activePrimitive?.status === 'running') {
        showToastInternal('已有定距动作正在执行', 'warn');
        return;
      }

      const handle = rosClient.sendActionGoal<
        MotionPrimitiveGoal,
        MotionPrimitiveFeedback,
        MotionPrimitiveResult
      >(ACTIONS.motionPrimitive.name, ACTIONS.motionPrimitive.type, goal, (fb) => {
        const cur = get().activePrimitive;
        if (!cur || cur.goalId !== handle.id) return;
        set({
          activePrimitive: {
            ...cur,
            traveled: Number.isFinite(fb?.traveled) ? fb.traveled : cur.traveled,
            progress: clamp(fb?.progress ?? cur.progress, 0, 1),
          },
        });
      });

      set({
        activePrimitive: {
          goalId: handle.id,
          type: goal.type,
          targetDistance: goal.distance,
          traveled: 0,
          progress: 0,
          status: 'running',
        },
      });

      try {
        const env = await handle.promise;
        const cur = get().activePrimitive;
        if (!cur || cur.goalId !== handle.id) return;

        const succeeded = env.values?.success === true || (env.result && env.values?.success !== false);
        const canceled =
          !succeeded &&
          (env.status === 5 ||
            Boolean(env.values?.message && env.values.message.toLowerCase().includes('cancel')));
        const status = succeeded ? 'succeeded' : canceled ? 'canceled' : 'failed';
        const message = env.values?.message ?? env.error ?? (succeeded ? '完成' : '执行失败');
        const traveled =
          typeof env.values?.traveled === 'number' && Number.isFinite(env.values.traveled)
            ? env.values.traveled
            : cur.traveled;

        set({
          activePrimitive: {
            ...cur,
            traveled,
            progress: succeeded ? 1 : cur.progress,
            status,
            message,
          },
        });
        showToastInternal(
          succeeded ? `动作完成 (${traveled.toFixed(2)})` : `动作结束: ${message}`,
          succeeded ? 'success' : canceled ? 'info' : 'warn',
        );
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        const cur = get().activePrimitive;
        if (cur && cur.goalId === handle.id) {
          set({
            activePrimitive: {
              ...cur,
              status: 'failed',
              message,
            },
          });
        }
        showToastInternal(`动作异常: ${message}`, 'error');
      }
    },

    cancelMotionPrimitive: async () => {
      const active = get().activePrimitive;
      if (active && active.status === 'running') {
        rosClient.cancelActionGoal(active.goalId, ACTIONS.motionPrimitive.name);
      }
      if (rosClient.isConnected()) {
        try {
          await rosClient.callService<Record<string, never>, TriggerResponse>(
            SERVICES.motionStop.name,
            SERVICES.motionStop.type,
            {},
            3000,
          );
        } catch {
          // Best-effort belt-and-suspenders stop
        }
      }
    },

    // ---- Actions — Navigation & Waypoints ----

    sendNavGoal: (pose, name) => {
      if (get().eStopLocked) {
        showToastInternal('急停已锁定，请先解锁', 'warn');
        return;
      }
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return;
      }
      manualOverrideCancelSent = false;

      const trimmedName = name?.trim();
      if (trimmedName) {
        const data = serializeNavCommand({
          cmd: 'navigate_waypoints',
          waypoints: [
            {
              id: `goal_${Date.now()}`,
              name: trimmedName,
              x: pose.x,
              y: pose.y,
              yaw: pose.yaw,
            },
          ],
          loop: false,
        });
        rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
        showToastInternal(`正在导航至 ${trimmedName}`, 'info');
        return;
      }

      const goalMsg = buildGoalPoseMsg(pose, 'map');
      rosClient.publish(TOPICS.goalPose.name, goalMsg, TOPICS.goalPose.type);
      showToastInternal('已发送导航目标', 'info');
    },

    sendNavRoute: (waypointsArg, loopArg) => {
      if (get().eStopLocked) {
        showToastInternal('急停已锁定，请先解锁', 'warn');
        return;
      }
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return;
      }

      const state = get();
      let route: NavWaypoint[];
      if (Array.isArray(waypointsArg) && waypointsArg.length > 0) {
        route = waypointsArg;
      } else {
        const byId = new Map(state.waypoints.map((w) => [w.id, w]));
        route = state.routeQueueIds
          .map((id) => byId.get(id))
          .filter((w): w is NavWaypoint => w !== undefined);
      }

      if (route.length === 0) {
        showToastInternal('请先向巡航队列添加点位', 'warn');
        return;
      }

      const loop = loopArg ?? state.routeLoop;
      manualOverrideCancelSent = false;
      const data = serializeNavCommand({
        cmd: 'navigate_waypoints',
        waypoints: route.map((w) => ({
          id: w.id,
          name: w.name,
          x: w.x,
          y: w.y,
          yaw: w.yaw,
        })),
        loop,
      });
      rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
      showToastInternal(
        `开始多点巡航 (${route.length} 点${loop ? ' · 循环' : ''})`,
        'info',
      );
    },

    cancelNav: async () => {
      set({ navPath: [] });
      if (!rosClient.isConnected()) {
        return;
      }
      try {
        const res = await rosClient.callService<Record<string, never>, TriggerResponse>(
          SERVICES.navCancel.name,
          SERVICES.navCancel.type,
          {},
          4000,
        );
        if (res?.success) {
          showToastInternal('已取消自动导航', 'info');
        } else {
          showToastInternal(res?.message || '取消导航失败', 'warn');
        }
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`取消导航出错: ${message}`, 'error');
      }
    },

    setNavPaused: async (paused: boolean) => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return false;
      }
      try {
        const res = await rosClient.callService<SetBoolRequest, SetBoolResponse>(
          SERVICES.navPause.name,
          SERVICES.navPause.type,
          { data: paused },
          4000,
        );
        if (res?.success) {
          showToastInternal(paused ? '已暂停导航' : '已继续导航', 'info');
          return true;
        }
        showToastInternal(res?.message || '导航暂停/继续失败', 'error');
        return false;
      } catch (err) {
        const message = err instanceof Error ? err.message : String(err);
        showToastInternal(`导航控制出错: ${message}`, 'error');
        return false;
      }
    },

    skipNavWaypoint: () => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return;
      }
      const data = serializeNavCommand({ cmd: 'skip_waypoint' });
      rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
      showToastInternal('已跳过当前航点', 'info');
    },

    publishInitialPose: (pose) => {
      if (!rosClient.isConnected()) {
        showToastInternal('未连接到机器人', 'error');
        return;
      }
      const msg = buildInitialPoseMsg(pose, 'map');
      rosClient.publish(TOPICS.initialPose.name, msg, TOPICS.initialPose.type);
      showToastInternal('已发布初始位姿', 'success');
    },

    saveWaypoint: (name, pose) => {
      const state = get();
      const trimmed = name.trim() || `点位 ${state.waypoints.length + 1}`;
      const wp: NavWaypoint = {
        id: `wp_${Date.now()}_${Math.random().toString(36).slice(2, 6)}`,
        name: trimmed,
        x: Math.round(pose.x * 1000) / 1000,
        y: Math.round(pose.y * 1000) / 1000,
        yaw: Math.round(pose.yaw * 10000) / 10000,
        created_at: Math.floor(Date.now() / 1000),
      };
      const nextWaypoints = [...state.waypoints, wp];
      set({ waypoints: nextWaypoints });
      void persistWaypoints(nextWaypoints);

      if (rosClient.isConnected()) {
        const data = serializeNavCommand({ cmd: 'save_waypoint', waypoint: wp });
        rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
      }
      showToastInternal(`已保存点位: ${wp.name}`, 'success');
      return wp;
    },

    deleteWaypoint: (id) => {
      const state = get();
      const nextWaypoints = state.waypoints.filter((w) => w.id !== id);
      const nextQueue = state.routeQueueIds.filter((qId) => qId !== id);
      set({ waypoints: nextWaypoints, routeQueueIds: nextQueue });
      void persistWaypoints(nextWaypoints);

      if (rosClient.isConnected()) {
        const data = serializeNavCommand({ cmd: 'delete_waypoint', id });
        rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
      }
      showToastInternal('已删除点位', 'info');
    },

    renameWaypoint: (id, name) => {
      const trimmed = name.trim();
      if (!trimmed) {
        showToastInternal('点位名称不能为空', 'warn');
        return;
      }
      const nextWaypoints = get().waypoints.map((w) =>
        w.id === id ? { ...w, name: trimmed } : w,
      );
      set({ waypoints: nextWaypoints });
      void persistWaypoints(nextWaypoints);

      if (rosClient.isConnected()) {
        const data = serializeNavCommand({ cmd: 'rename_waypoint', id, name: trimmed });
        rosClient.publish(TOPICS.navCommand.name, { data }, TOPICS.navCommand.type);
      }
      showToastInternal(`已重命名为: ${trimmed}`, 'success');
    },

    addToRouteQueue: (waypointId) => {
      const state = get();
      if (!state.waypoints.some((w) => w.id === waypointId)) {
        return;
      }
      set({ routeQueueIds: [...state.routeQueueIds, waypointId] });
    },

    removeFromRouteQueue: (index) => {
      const queue = get().routeQueueIds;
      if (index < 0 || index >= queue.length) {
        return;
      }
      set({ routeQueueIds: [...queue.slice(0, index), ...queue.slice(index + 1)] });
    },

    clearRouteQueue: () => {
      set({ routeQueueIds: [] });
    },

    setRouteLoop: (loop) => {
      set({ routeLoop: loop });
    },
  };
});
