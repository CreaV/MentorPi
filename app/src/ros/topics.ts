/**
 * Exact ROS 2 topic, service, and action names and message types
 * matching MentorPi packages under src/.
 */

export interface RosEndpoint {
  readonly name: string;
  readonly type: string;
}

export const TOPICS = {
  // Control outputs (client -> robot)
  cmdVel: {
    name: '/cmd_vel',
    type: 'geometry_msgs/msg/Twist',
  },
  gimbalCmd: {
    name: '/gimbal/cmd',
    type: 'mentorpi_msgs/msg/Gimbal',
  },
  buzzer: {
    name: '/buzzer',
    type: 'mentorpi_msgs/msg/Buzzer',
  },

  // Robot state & telemetry (robot -> client)
  modeStatus: {
    name: '/mode/status',
    type: 'std_msgs/msg/String',
  },
  battery: {
    name: '/battery',
    type: 'sensor_msgs/msg/BatteryState',
  },
  guardBlocked: {
    name: '/guard/blocked',
    type: 'std_msgs/msg/String',
  },
  odometryFiltered: {
    name: '/odometry/filtered',
    type: 'nav_msgs/msg/Odometry',
  },
  imuData: {
    name: '/imu/data',
    type: 'sensor_msgs/msg/Imu',
  },
  tfStatic: {
    name: '/tf_static',
    type: 'tf2_msgs/msg/TFMessage',
  },
  tf: {
    name: '/tf',
    type: 'tf2_msgs/msg/TFMessage',
  },
  gimbalJointStates: {
    name: '/gimbal/joint_states',
    type: 'sensor_msgs/msg/JointState',
  },
  followStatus: {
    name: '/follow/status',
    type: 'std_msgs/msg/String',
  },
  systemHealth: {
    name: '/system/health',
    type: 'std_msgs/msg/String',
  },

  // High-bandwidth perception & mapping streams (lazy-subscribed)
  scan: {
    name: '/scan',
    type: 'sensor_msgs/msg/LaserScan',
  },
  map: {
    name: '/map',
    type: 'nav_msgs/msg/OccupancyGrid',
  },
  rtabmapGridMap: {
    name: '/rtabmap/grid_map',
    type: 'nav_msgs/msg/OccupancyGrid',
  },
  goalPose: {
    name: '/goal_pose',
    type: 'geometry_msgs/msg/PoseStamped',
  },
  initialPose: {
    name: '/initialpose',
    type: 'geometry_msgs/msg/PoseWithCovarianceStamped',
  },
  navPlan: {
    name: '/nav/plan',
    type: 'nav_msgs/msg/Path',
  },
  navStatus: {
    name: '/nav/status',
    type: 'std_msgs/msg/String',
  },
  navWaypoints: {
    name: '/nav/waypoints',
    type: 'std_msgs/msg/String',
  },
  navCommand: {
    name: '/nav/command',
    type: 'std_msgs/msg/String',
  },
  geminiEco: {
    name: '/viewer/color_compressed',
    type: 'sensor_msgs/msg/CompressedImage',
  },
  geminiSmooth: {
    name: '/camera/color/image_raw/compressed',
    type: 'sensor_msgs/msg/CompressedImage',
  },
  monoEco: {
    name: '/viewer/mono_compressed',
    type: 'sensor_msgs/msg/CompressedImage',
  },
  monoSmooth: {
    name: '/mono_cam/image_raw/compressed',
    type: 'sensor_msgs/msg/CompressedImage',
  },
  viewerPoints3d: {
    name: '/viewer/points_3d',
    type: 'sensor_msgs/msg/PointCloud2',
  },
  depthPoints: {
    name: '/camera/depth/points',
    type: 'sensor_msgs/msg/PointCloud2',
  },
  rtabmapCloud: {
    name: '/rtabmap/cloud',
    type: 'sensor_msgs/msg/PointCloud2',
  },
} as const satisfies Record<string, RosEndpoint>;

export const SERVICES = {
  setMode: {
    name: '/mode/set',
    type: 'mentorpi_msgs/srv/SetMode',
  },
  listMaps: {
    name: '/mode/list_maps',
    type: 'mentorpi_msgs/srv/ListMaps',
  },
  serializeMap: {
    name: '/slam_toolbox/serialize_map',
    type: 'slam_toolbox/srv/SerializePoseGraph',
  },
  followEnable: {
    name: '/follow/enable',
    type: 'std_srvs/srv/SetBool',
  },
  followReset: {
    name: '/follow/reset',
    type: 'std_srvs/srv/Trigger',
  },
  motionStop: {
    name: '/motion/stop',
    type: 'std_srvs/srv/Trigger',
  },
  baseSetParameters: {
    name: '/mentorpi_base/set_parameters',
    type: 'rcl_interfaces/srv/SetParameters',
  },
  baseGetParameters: {
    name: '/mentorpi_base/get_parameters',
    type: 'rcl_interfaces/srv/GetParameters',
  },
  navCancel: {
    name: '/nav/cancel',
    type: 'std_srvs/srv/Trigger',
  },
  navPause: {
    name: '/nav/pause',
    type: 'std_srvs/srv/SetBool',
  },
} as const satisfies Record<string, RosEndpoint>;

export const ACTIONS = {
  motionPrimitive: {
    name: '/motion/primitive',
    type: 'mentorpi_msgs/action/MotionPrimitive',
  },
} as const satisfies Record<string, RosEndpoint>;

/** ROS 2 rcl_interfaces/msg/ParameterType enum values used by parameter services. */
export const ROS_PARAMETER_TYPE = {
  NOT_SET: 0,
  BOOL: 1,
  INTEGER: 2,
  DOUBLE: 3,
  STRING: 4,
} as const;
