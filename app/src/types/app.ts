import type {
  ActiveRobotMode,
  BlockedDirection,
  FollowStatusTelemetry,
  MotionPrimitiveGoal,
  MotionPrimitiveType,
  NavStatusTelemetry,
  NavWaypoint,
  OccupancyGridInfo,
  Quaternion,
  RobotMode,
  SystemHealthTelemetry,
} from './ros';

export type ConnectionState = 'disconnected' | 'connecting' | 'connected' | 'reconnecting' | 'error';

export interface ConnectionPreset {
  id: string;
  name: string;
  host: string;
  port: number;
}

export type MainViewportMode = 'gemini' | 'mono' | 'lidar' | 'map2d' | 'pointcloud3d';
export type PointCloudSourceMode = 'auto' | 'rtabmap' | 'raw_depth';
export type PipContentMode = 'secondary_cam' | 'lidar' | 'attitude' | 'hidden';
export type VideoQualityMode = 'eco' | 'smooth'; // eco=2Hz /viewer/*, smooth=8-10Hz full compressed
export type SpeedGear = 'low' | 'mid' | 'high';
export type DrawerTab = 'modes' | 'nav' | 'primitives' | 'health' | 'connection';
export type MapInteractionMode = 'browse' | 'goal' | 'waypoint' | 'initial_pose';

export interface SpeedLimits {
  linear: number;  // m/s
  angular: number; // rad/s
  label: string;
}

export const SPEED_GEARS: Record<SpeedGear, SpeedLimits> = {
  low: { linear: 0.16, angular: 0.65, label: '低速' },
  mid: { linear: 0.28, angular: 1.05, label: '中速' },
  high: { linear: 0.40, angular: 1.50, label: '高速' },
};

export interface BatteryStatus {
  voltage: number | null;
  present: boolean;
  percentage: number | null; // 0..100 for 2S LiPo 6.4V..8.4V
  state: 'unknown' | 'ok' | 'low' | 'critical' | 'switch_off' | 'absent';
  updatedAt: number | null;
}

export interface AttitudeState {
  rollDeg: number;
  pitchDeg: number;
  yawDeg: number;
  source: 'tf_static' | 'default_calibrated';
  updatedAt: number | null;
}

export interface Pose2D {
  x: number;
  y: number;
  yaw: number;
}

export interface VelocityState {
  vx: number;
  vy: number;
  wz: number;
  pose: Pose2D;
  updatedAt: number | null;
}

export interface GimbalState {
  pitchDeg: number; // [0..180], center 90
  yawDeg: number;   // [0..180], center 90
  updatedAt: number | null;
}

export interface LidarPoint {
  x: number; // meters, +x forward (REP-103)
  y: number; // meters, +y left (REP-103)
  r: number; // distance in meters
  angle: number; // radians
}

export interface LidarSectors {
  front: number;
  back: number;
  left: number;
  right: number;
}

export interface LidarState {
  points: LidarPoint[];
  sectors: LidarSectors;
  rangeMax: number;
  updatedAt: number | null;
}

export interface Map2DState {
  imageUri: string | null; // data:image/png;base64,...
  info: OccupancyGridInfo | null;
  sourceTopic: string | null;
  updatedAt: number | null;
}

export interface Point3D {
  x: number; // meters, base_link +x forward
  y: number; // meters, base_link +y left
  z: number; // meters, base_link +z up
  r?: number; // 0..255 optional RGB
  g?: number;
  b?: number;
}

export interface PointCloud3DState {
  points: Point3D[];
  totalPoints: number;
  sourceTopic: string | null;
  frameId: string | null;
  hasRgb: boolean;
  fps: number;
  updatedAt: number | null;
}

export interface CameraFrameState {
  uri: string | null; // data:image/jpeg;base64,...
  fps: number;
  updatedAt: number | null;
}

export interface ActivePrimitiveState {
  goalId: string;
  type: MotionPrimitiveType;
  targetDistance: number;
  traveled: number;
  progress: number; // 0..1
  status: 'running' | 'succeeded' | 'failed' | 'canceled';
  message?: string;
}

export interface ToastMessage {
  id: number;
  text: string;
  level: 'info' | 'success' | 'warn' | 'error';
}

export interface RobotStoreState {
  // Connection
  connectionState: ConnectionState;
  lastError: string | null;
  rttMs: number | null;
  presets: ConnectionPreset[];
  activePresetId: string;

  // UI & Viewport configuration
  mainViewport: MainViewportMode;
  pipMode: PipContentMode;
  videoQuality: VideoQualityMode;
  speedGear: SpeedGear;
  rightStickGimbal: boolean;
  drawerOpen: boolean;
  drawerTab: DrawerTab;

  // Safety
  eStopLocked: boolean;
  obstacleGuardEnabled: boolean | null;
  blockedDirections: BlockedDirection[];

  // Mode & Maps
  currentMode: RobotMode;
  modeSwitching: boolean;
  maps2d: string[];
  maps3d: string[];
  mapsLoading: boolean;
  slam3dLoadAllNodes: boolean;

  // Telemetry
  battery: BatteryStatus;
  attitude: AttitudeState;
  baseFromImuQuat: Quaternion;
  velocity: VelocityState;
  mapToOdom: Pose2D | null;
  gimbal: GimbalState;
  followStatus: FollowStatusTelemetry | null;
  followPaused: boolean;
  systemHealth: SystemHealthTelemetry | null;

  // Visual feeds
  geminiFrame: CameraFrameState;
  monoFrame: CameraFrameState;
  lidar: LidarState;
  map2d: Map2DState;
  pointCloud3d: PointCloud3DState;
  pointCloudSource: PointCloudSourceMode;

  // Motion primitives
  activePrimitive: ActivePrimitiveState | null;

  // Navigation & Map Waypoints
  navStatus: NavStatusTelemetry | null;
  navPath: Pose2D[];
  waypoints: NavWaypoint[];
  waypointsSyncedFromRobot: boolean;
  routeQueueIds: string[];
  routeLoop: boolean;

  // Toast
  toast: ToastMessage | null;

  // Actions — Connection
  hydratePresets: () => Promise<void>;
  connectToPreset: (presetId?: string) => void;
  disconnect: () => void;
  addPreset: (preset: Omit<ConnectionPreset, 'id'>) => void;
  updatePreset: (preset: ConnectionPreset) => void;
  deletePreset: (presetId: string) => void;

  // Actions — UI
  setMainViewport: (mode: MainViewportMode) => void;
  setPipMode: (mode: PipContentMode) => void;
  cyclePipMode: () => void;
  swapPipWithMain: () => void;
  setVideoQuality: (quality: VideoQualityMode) => void;
  setPointCloudSource: (source: PointCloudSourceMode) => void;
  setSpeedGear: (gear: SpeedGear) => void;
  setRightStickGimbal: (enabled: boolean) => void;
  openDrawer: (tab?: DrawerTab) => void;
  closeDrawer: () => void;
  setDrawerTab: (tab: DrawerTab) => void;
  setSlam3dLoadAllNodes: (enabled: boolean) => void;
  showToast: (text: string, level?: ToastMessage['level']) => void;
  clearToast: () => void;

  // Actions — Driving & Safety
  setChassisInput: (vxNorm: number, vyNorm: number, wzNorm: number) => void;
  releaseChassisLeft: () => void;
  releaseChassisRight: () => void;
  triggerEStop: () => Promise<void>;
  unlockEStop: () => void;
  handleAppBackground: () => void;

  // Actions — Gimbal & Buzzer
  setGimbalAngles: (pitchDeg: number, yawDeg: number) => void;
  nudgeGimbal: (deltaPitchDeg: number, deltaYawDeg: number) => void;
  centerGimbal: () => void;
  ringBuzzer: () => void;

  // Actions — Mode / Maps / Follow / Guard / Primitives
  switchMode: (
    mode: ActiveRobotMode,
    options?: { mapFile?: string; databasePath?: string; loadAllNodes?: boolean },
  ) => Promise<boolean>;
  fetchMaps: (mode: 'loc_2d' | 'loc_3d' | 'slam_3d') => Promise<void>;
  saveMap2D: (mapName: string) => Promise<boolean>;
  setFollowEnabled: (enabled: boolean) => Promise<boolean>;
  resetFollowTarget: () => Promise<boolean>;
  setObstacleGuard: (enabled: boolean) => Promise<boolean>;
  sendMotionPrimitive: (goal: MotionPrimitiveGoal) => Promise<void>;
  cancelMotionPrimitive: () => Promise<void>;

  // Actions — Navigation & Waypoints
  sendNavGoal: (pose: Pose2D, name?: string) => void;
  sendNavRoute: (waypoints?: NavWaypoint[], loop?: boolean) => void;
  cancelNav: () => Promise<void>;
  setNavPaused: (paused: boolean) => Promise<boolean>;
  skipNavWaypoint: () => void;
  publishInitialPose: (pose: Pose2D) => void;
  saveWaypoint: (name: string, pose: Pose2D) => NavWaypoint;
  deleteWaypoint: (id: string) => void;
  renameWaypoint: (id: string, name: string) => void;
  addToRouteQueue: (waypointId: string) => void;
  removeFromRouteQueue: (index: number) => void;
  clearRouteQueue: () => void;
  setRouteLoop: (loop: boolean) => void;
}
