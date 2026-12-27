/**
 * Shared ROS 2 message, service, action, and telemetry JSON contracts.
 * Verified against src/mentorpi_msgs, mentorpi_base, mentorpi_supervisor,
 * mentorpi_follow, mentorpi_motion, and system_health_node.
 */

export type RobotMode =
  | 'idle'
  | 'slam_2d'
  | 'slam_3d'
  | 'loc_2d'
  | 'loc_3d'
  | 'follow'
  | 'unknown';

export type ActiveRobotMode = Exclude<RobotMode, 'unknown'>;

export interface RosTime {
  sec: number;
  nanosec: number;
}

export interface RosHeader {
  stamp?: RosTime;
  frame_id: string;
}

export interface Vector3 {
  x: number;
  y: number;
  z: number;
}

export interface Quaternion {
  x: number;
  y: number;
  z: number;
  w: number;
}

export interface Pose {
  position: Vector3;
  orientation: Quaternion;
}

export interface TwistMsg {
  linear: Vector3;
  angular: Vector3;
}

export interface GimbalMsg {
  pitch: number; // degrees [0, 180], center 90 (+pitch tilts down)
  yaw: number;   // degrees [0, 180], center 90 (+yaw turns left)
}

export interface BuzzerMsg {
  freq: number;     // Hz, 0 silences
  on_time: number;  // seconds
  off_time: number; // seconds
  repeat: number;   // cycle count
}

export interface BatteryStateMsg {
  header?: RosHeader;
  voltage: number;
  present: boolean;
  percentage?: number;
}

export interface ImuMsg {
  header?: RosHeader;
  orientation: Quaternion;
  orientation_covariance: number[];
  angular_velocity: Vector3;
  linear_acceleration: Vector3;
}

export interface JointStateMsg {
  header?: RosHeader;
  name: string[];
  position: number[];
}

export interface OdometryMsg {
  header?: RosHeader;
  child_frame_id?: string;
  pose: {
    pose: Pose;
  };
  twist: {
    twist: TwistMsg;
  };
}

export interface TransformStampedMsg {
  header: RosHeader;
  child_frame_id: string;
  transform: {
    translation: Vector3;
    rotation: Quaternion;
  };
}

export interface TFMessage {
  transforms: TransformStampedMsg[];
}

export interface CompressedImageMsg {
  header?: RosHeader;
  format: string;
  data: string; // base64 JPEG from rosbridge
}

export interface LaserScanMsg {
  header?: RosHeader;
  angle_min: number;
  angle_max: number;
  angle_increment: number;
  range_min: number;
  range_max: number;
  ranges: Array<number | null>;
  intensities?: Array<number | null>;
}

export interface OccupancyGridInfo {
  resolution: number;
  width: number;
  height: number;
  origin: Pose;
}

export interface OccupancyGridMsg {
  header?: RosHeader;
  info: OccupancyGridInfo;
  data: number[]; // -1 unknown, 0..100 occupancy
}

export interface PointFieldMsg {
  name: string;
  offset: number;
  datatype: number; // 7 = FLOAT32, 6 = UINT32, 2 = UINT8
  count: number;
}

export interface PointCloud2Msg {
  header?: RosHeader;
  height: number;
  width: number;
  fields: PointFieldMsg[];
  is_bigendian: boolean;
  point_step: number;
  row_step: number;
  data: string | number[]; // base64 string or byte array from rosbridge
  is_dense?: boolean;
}

export interface PoseStampedMsg {
  header: RosHeader;
  pose: Pose;
}

export interface PoseWithCovarianceStampedMsg {
  header: RosHeader;
  pose: {
    pose: Pose;
    covariance: number[]; // 36 elements
  };
}

export interface PathMsg {
  header?: RosHeader;
  poses: PoseStampedMsg[];
}

export type NavState =
  | 'idle'
  | 'planning'
  | 'navigating'
  | 'replanning'
  | 'paused'
  | 'succeeded'
  | 'failed'
  | 'canceled';

export interface NavWaypoint {
  id: string;
  name: string;
  x: number;
  y: number;
  yaw: number; // radians in map frame
  created_at?: number;
}

export interface NavStatusTelemetry {
  state: NavState;
  goal_name: string | null;
  goal_pose: { x: number; y: number; yaw: number } | null;
  distance_remaining_m: number | null;
  eta_s: number | null;
  current_waypoint_index: number;
  total_waypoints: number;
  loop: boolean;
  replan_count: number;
  map_ready: boolean;
  map_topic: string | null;
  tf_ready: boolean;
  message: string;
  timestamp_s: number;
  receivedAt?: number;
}

export interface StringMsg {
  data: string;
}

export type BlockedDirection = 'front' | 'front_low' | 'back' | 'left' | 'right';

export interface FollowStatusTelemetry {
  state: string;
  bearing_deg?: number;
  distance_m?: number;
  range_source?: string;
  gimbal_yaw_deg?: number;
  gimbal_pitch_deg?: number;
  vx?: number;
  vy?: number;
  wz?: number;
  receivedAt: number;
}

export interface SystemHealthTelemetry {
  timestamp_s: number;
  hostname: string;
  uptime_s: number | null;
  cpu_percent: number | null;
  load_1m: number | null;
  mem_used_mb: number | null;
  mem_total_mb: number | null;
  mem_percent: number | null;
  soc_temp_c: number | null;
  ext5v_v: number | null;
  throttled_hex: string | null;
  throttled_flags: string[] | null;
  wifi_iface: string | null;
  wifi_rssi_dbm: number | null;
  ip_addresses: Record<string, string>;
  errors: string[];
  receivedAt?: number;
}

// ---- Services ----

export interface SetModeRequest {
  mode: ActiveRobotMode;
  map_file: string;
  database_path: string;
  load_all_nodes: boolean;
}

export interface SetModeResponse {
  success: boolean;
  message: string;
  current_mode: string;
}

export interface ListMapsRequest {
  mode: 'loc_2d' | 'loc_3d' | 'slam_3d';
}

export interface ListMapsResponse {
  maps: string[];
}

export interface SetBoolRequest {
  data: boolean;
}

export interface SetBoolResponse {
  success: boolean;
  message: string;
}

export interface TriggerResponse {
  success: boolean;
  message: string;
}

export interface SerializePoseGraphRequest {
  filename: string;
}

export interface SerializePoseGraphResponse {
  result?: number;
}

// ---- Motion Primitive Action ----

export type MotionPrimitiveType = 'forward' | 'strafe' | 'rotate';

export interface MotionPrimitiveGoal {
  type: MotionPrimitiveType;
  distance: number; // m for forward/strafe, rad for rotate
  max_speed: number; // 0 = server default
  timeout: number;   // 0 = auto
}

export interface MotionPrimitiveFeedback {
  traveled: number;
  progress: number; // 0..1
}

export interface MotionPrimitiveResult {
  success: boolean;
  message: string;
  traveled: number;
}
