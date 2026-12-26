"""
Always-on base hardware. Started by remote.launch.py and remains running
across mode switches handled by mentorpi_supervisor.

Includes: base_node (serial), STM32 IMU Madgwick filter, EKF, Gemini 2
RGB-D camera (always-on preview source), joystick + teleop, lidar, and
the base_link static TF tree.

The Gemini 2 lives here (not in slam_3d) so /camera/color/image_raw is
available across all modes for live preview. Switching to slam_3d adds
rtabmap on top of the already-running camera streams.
"""
import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


JOYSTICK_DEVICE = '/dev/input/js0'


def joystick_teleop_parameters():
    device_id = Path('/sys/class/input') / Path(JOYSTICK_DEVICE).name / 'device/id'
    try:
        vendor = (device_id / 'vendor').read_text().strip()
        product = (device_id / 'product').read_text().strip()
    except OSError:
        return {}

    if (vendor, product) == ('2563', '0575'):
        # Linux joydev: ABS_X, ABS_Y, ABS_Z, ABS_RZ, HAT0X, HAT0Y.
        return {'axis_rx': 2, 'axis_ry': 3}
    return {}


def generate_launch_description():
    bringup_dir = get_package_share_directory('mentorpi_bringup')
    description_dir = get_package_share_directory('mentorpi_description')
    robot_xacro = os.path.join(description_dir, 'urdf', 'mentorpi.xacro')

    with_so101 = LaunchConfiguration('with_so101')
    with_mono_cam = LaunchConfiguration('with_mono_cam')
    mono_cam_device = LaunchConfiguration('mono_cam_device')

    return LaunchDescription([
        # SO-101 机械臂已物理安装时置 true: URDF 长出臂 TF 树, 雷达输出
        # 插入 laser_filters 后向角度掩膜(滤掉收拢臂的自体回波)。
        # 未装臂保持 false —— TF/扫描链路与从前完全一致。
        DeclareLaunchArgument('with_so101', default_value='false',
            description='SO-101 arm installed: arm TF tree + lidar rear-sector mask'),

        # 2-DOF 云台 + 原装单目 USB 摄像头共存开关:
        #   true  = URDF 长出雷达上方跨桥 + 云台 2 自由度 TF, 且常驻启动 /mono_cam/*
        #   false = 仅 Gemini 2 常驻; supervisor 切 follow 模式时再按需起单目驱动
        DeclareLaunchArgument('with_mono_cam', default_value='false',
            description='Always-on gimbal mono camera (/mono_cam/*) + gimbal TF tree'),
        DeclareLaunchArgument('mono_cam_device', default_value='/dev/mono_cam',
            description='Stable V4L2 device path for the gimbal USB camera'),

        # Fixed geometry comes from xacro. Runtime mode omits base_footprint
        # (EKF owns odom->base_link) and Orbbec-owned camera internal frames.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', robot_xacro, ' runtime_mode:=true',
                             ' with_so101:=', with_so101,
                             ' with_mono_cam:=', with_mono_cam]),
                    value_type=str,
                ),
            }],
        ),

        # Zero-position /joint_states for the wheel joints (no encoder
        # feedback on this base) merged with /gimbal/joint_states from
        # base_node when the 2-DOF gimbal is present.
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            parameters=[{
                'source_list': ['/gimbal/joint_states'],
            }],
        ),

        # Serial driver -- /odom 50Hz + /imu/data_raw. odom TF provided by EKF.
        Node(
            package='mentorpi_base',
            executable='base_node',
            name='mentorpi_base',
            parameters=[{
                # Stable USB by-id path: ttyACMx number changes after USB
                # re-enumeration (observed ttyACM0 -> ttyACM1 mid-session),
                # which left base_node retrying a dead path and silently broke
                # cmd_vel/gimbal/buzzer until reboot.
                'port': '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B21250490-if00',
                'baudrate': 1000000,
                'publish_odom_tf': False,
            }],
            output='screen',
        ),

        # STM32 IMU Madgwick filter -- /imu/data_raw -> /imu/data
        Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter_madgwick_node',
            output='screen',
            parameters=[os.path.join(bringup_dir, 'config', 'imu_filter.yaml')],
        ),

        # EKF -- /odom + /imu/data -> /odometry/filtered + TF odom->base_link
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(bringup_dir, 'config', 'ekf.yaml')],
        ),

        # Gemini 2 (RGB-D, IMU disabled). Always on so preview / 3D SLAM share
        # the same camera instance -- starting slam_3d does NOT relaunch camera.
        # 由 camera_watchdog 托管 (spawns camera.launch.py): orbbec driver 的
        # USB wedge ("openUsbDevice failed" 后死循环, 服务重启时高发) 需要
        # usbreset + driver 重启才能恢复, watchdog 检测到帧停发时自动做。
        Node(
            package='mentorpi_bringup',
            executable='camera_watchdog',
            name='camera_watchdog',
            output='screen',
        ),

        # Optional always-on gimbal monocular camera (/mono_cam/*).
        # Left off by default so SLAM modes pay zero extra USB/CPU cost;
        # follow.launch.py starts it on demand unless with_mono_cam:=true.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'mono_camera.launch.py')
            ),
            launch_arguments={
                'video_device': mono_cam_device,
            }.items(),
            condition=IfCondition(with_mono_cam),
        ),

        # Bounded motion primitives (voice / VLA / agent execution substrate).
        # Idle unless an action goal arrives; always stops the base on
        # completion/cancel/timeout/stale-odom.
        Node(
            package='mentorpi_motion',
            executable='motion_node',
            name='mentorpi_motion',
            output='screen',
        ),

        # Joystick (joy_linux bypasses SDL2 issues with the BTP-KP20D dongle).
        Node(
            package='joy_linux',
            executable='joy_linux_node',
            name='joy_node',
            output='screen',
            parameters=[{'dev': JOYSTICK_DEVICE}],
        ),

        # Teleop -- /joy -> /cmd_vel + /gimbal/cmd
        Node(
            package='mentorpi_teleop',
            executable='teleop_node',
            name='mentorpi_teleop',
            output='screen',
            parameters=[joystick_teleop_parameters()],
        ),

        # MS200 lidar。装臂时改发 /scan_raw, 由下面的 scan_mask 滤波后
        # 再发 /scan —— 下游(slam/guard/rtabmap)始终只认 /scan。
        Node(
            package='oradar_lidar',
            executable='oradar_scan',
            name='oradar_ros',
            output='screen',
            parameters=[
                {'device_model': 'MS200'},
                {'frame_id': 'laser_frame'},
                {'scan_topic': PythonExpression(
                    ["'/scan_raw' if '", with_so101, "' == 'true' else '/scan'"])},
                {'port_name': '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'},
                {'baudrate': 230400},
                {'angle_min': 0.0},
                {'angle_max': 360.0},
                {'range_min': 0.05},
                {'range_max': 12.0},
                {'clockwise': False},
                {'motor_speed': 10},
            ],
        ),

        # SO-101 自体掩膜: 真实网格交线 + 5° 余量给出雷达后向 ±24° 扇区, 把这些
        # 自体回波从 /scan 里剔除, 否则 slam_toolbox/rtabmap 会把"跟着
        # 机器人走的常量弧"当环境特征, guard 会把自己的臂当持续障碍。
        # 代价: 该扇区内的真实障碍也不可见 -> 倒车靠 depth/低速策略兜底。
        # 角度见 config/scan_mask_so101.yaml, 装臂实测后按需修。
        # 依赖: sudo apt install ros-jazzy-laser-filters
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_mask',
            output='screen',
            remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')],
            parameters=[os.path.join(bringup_dir, 'config', 'scan_mask_so101.yaml')],
            condition=IfCondition(with_so101),
        ),
    ])
