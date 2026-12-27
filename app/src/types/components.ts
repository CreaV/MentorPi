import type { BlockedDirection, NavStatusTelemetry, NavWaypoint } from './ros';
import type {
  AttitudeState,
  CameraFrameState,
  LidarState,
  MainViewportMode,
  Map2DState,
  PipContentMode,
  PointCloud3DState,
  PointCloudSourceMode,
  Pose2D,
  VideoQualityMode,
} from './app';

export interface CameraViewportProps {
  source: 'gemini' | 'mono';
  frame: CameraFrameState;
  quality: VideoQualityMode;
  onToggleQuality: () => void;
  /** Drag on camera surface nudges gimbal in degrees (pitch+, yaw+) */
  onGimbalDrag?: (deltaPitchDeg: number, deltaYawDeg: number) => void;
  dragEnabled?: boolean;
  compact?: boolean;
}

export interface LidarViewProps {
  lidar: LidarState;
  blockedDirections: BlockedDirection[];
  compact?: boolean;
}

export interface Map2DViewProps {
  map2d: Map2DState;
  robotPose: Pose2D | null; // in map frame (composed map->odom->base_link or odom fallback)
  lidar: LidarState;
  modeLabel: string;
  navStatus: NavStatusTelemetry | null;
  navPath: Pose2D[];
  waypoints: NavWaypoint[];
  routeQueueIds: string[];
  onSendGoal: (pose: Pose2D, name?: string) => void;
  onSaveWaypoint: (name: string, pose: Pose2D) => void;
  onDeleteWaypoint: (id: string) => void;
  onAddToRoute: (waypointId: string) => void;
  onPublishInitialPose: (pose: Pose2D) => void;
  onCancelNav: () => void;
}

export interface AttitudeHorizonProps {
  attitude: AttitudeState;
  compact?: boolean;
}

export interface PipWindowProps {
  mainViewport: MainViewportMode;
  pipMode: PipContentMode;
  geminiFrame: CameraFrameState;
  monoFrame: CameraFrameState;
  lidar: LidarState;
  blockedDirections: BlockedDirection[];
  attitude: AttitudeState;
  onSwapWithMain: () => void;
  onCycleMode: () => void;
}

export interface ObstacleOverlayProps {
  blockedDirections: BlockedDirection[];
}

export interface PointCloud3DViewProps {
  pointCloud: PointCloud3DState;
  lidar: LidarState;
  sourceMode: PointCloudSourceMode;
  onChangeSourceMode: (source: PointCloudSourceMode) => void;
  is3dSlamMode: boolean;
}
