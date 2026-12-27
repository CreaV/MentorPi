"""
Remote operation entry point.

Brings up:
  - base.launch.py             (always-on hardware + Gemini 2)
  - mentorpi_supervisor        (mode switcher: /mode/set, /mode/list_maps, /mode/status)
  - system_health_node         (/system/health JSON telemetry, controlled by enable_system_health)
  - viewer_pointcloud_node     (/viewer/points_3d lazy decimated 3D cloud, controlled by enable_viewer_pointcloud)
  - mentorpi_nav               (/nav/status, /nav/plan, /nav/waypoints 2D autonomous navigation, controlled by enable_nav)
  - foxglove_bridge      :8765 (ws -- desktop Foxglove Studio clients)
  - rosbridge_websocket  :9090 (ws -- AIRE voice skill, live_rerun.py, mobile SPA)
  - web_video_server     :8081 (http MJPEG -- browser <img> tag, needs enable_mobile_spa)
  - http.server          :8000 (http static -- the SPA itself, needs enable_mobile_spa)

Mobile/tablet flow:
  Browser -> http://<robot-ip>:8000/  -> SPA pulls assets, opens
  ws://<robot-ip>:9090 + http://<robot-ip>:8081/stream?topic=...

Desktop Foxglove Studio:
  ws://<robot-ip>:8765 + import foxglove_layout/mentorpi.json
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('mentorpi_bringup')
    supervisor_share = get_package_share_directory('mentorpi_supervisor')
    web_dir = os.path.join(supervisor_share, 'web')

    enable_mobile_spa = LaunchConfiguration('enable_mobile_spa')
    enable_system_health = LaunchConfiguration('enable_system_health')
    enable_viewer_pointcloud = LaunchConfiguration('enable_viewer_pointcloud')
    enable_nav = LaunchConfiguration('enable_nav')

    return LaunchDescription([
        # Foxglove Studio is the primary client and runs by default.
        # rosbridge (:9090) also runs by default: it is no longer just the
        # mobile SPA transport -- the AIRE voice skill (robot.* tools) and
        # scripts/live_rerun.py both depend on it.
        # The rest of the mobile SPA stack (web_video_server + static
        # http.server) stays dormant unless enabled with
        # `enable_mobile_spa:=true`.
        DeclareLaunchArgument('enable_mobile_spa', default_value='false',
            description='Start web_video_server + SPA HTTP server (mobile client)'),
        DeclareLaunchArgument('enable_system_health', default_value='true',
            description='Start Raspberry Pi system health publisher (/system/health)'),
        DeclareLaunchArgument('enable_viewer_pointcloud', default_value='true',
            description='Start lazy decimated 3D point cloud publisher (/viewer/points_3d)'),
        DeclareLaunchArgument('enable_nav', default_value='true',
            description='Start lightweight 2D autonomous navigation node (mentorpi_nav)'),

        DeclareLaunchArgument('foxglove_port', default_value='8765',
            description='foxglove_bridge websocket port'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090',
            description='rosbridge_websocket port (mobile SPA)'),
        DeclareLaunchArgument('video_port', default_value='8081',
            description='web_video_server HTTP port (MJPEG, mobile SPA)'),
        DeclareLaunchArgument('spa_port', default_value='8000',
            description='HTTP port serving the static SPA'),

        # SO-101 机械臂物理安装后置 true (透传给 base.launch.py: 臂 TF 树 +
        # 雷达后向自体掩膜)。systemd 部署改法: mentorpi-remote.service 的
        # ExecStart 里给 remote.launch.py 加 with_so101:=true。
        DeclareLaunchArgument('with_so101', default_value='false',
            description='SO-101 arm installed (passed through to base.launch.py)'),
        DeclareLaunchArgument('with_mono_cam', default_value='false',
            description='Always-on gimbal mono camera + TF (passed through to base.launch.py)'),
        DeclareLaunchArgument('mono_cam_device', default_value='/dev/mono_cam',
            description='Stable V4L2 device path for the gimbal USB camera'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'base.launch.py')
            ),
            launch_arguments={
                'with_so101': LaunchConfiguration('with_so101'),
                'with_mono_cam': LaunchConfiguration('with_mono_cam'),
                'mono_cam_device': LaunchConfiguration('mono_cam_device'),
            }.items(),
        ),

        Node(
            package='mentorpi_supervisor',
            executable='supervisor_node',
            name='mentorpi_supervisor',
            output='screen',
            parameters=[{
                'mono_cam_in_base': ParameterValue(
                    LaunchConfiguration('with_mono_cam'), value_type=bool),
            }],
        ),

        Node(
            package='mentorpi_supervisor',
            executable='system_health_node',
            name='system_health_node',
            output='screen',
            condition=IfCondition(enable_system_health),
        ),

        # 远程 3D 点云预览流 (2.5Hz, <=2400点, lazy: 没人订阅 /viewer/points_3d 时
        # 自动退订 /camera/depth/points, 零 CPU / 零带宽开销)。
        Node(
            package='mentorpi_supervisor',
            executable='viewer_pointcloud_node',
            name='viewer_pointcloud_node',
            output='screen',
            condition=IfCondition(enable_viewer_pointcloud),
        ),

        # 轻量 2D 自主导航 + 地图航点管理 (兼容 /map 与 /rtabmap/grid_map,
        # 空闲时 /cmd_vel 完全静默, 推手柄即时接管取消)。
        Node(
            package='mentorpi_nav',
            executable='nav_node',
            name='mentorpi_nav',
            output='screen',
            condition=IfCondition(enable_nav),
        ),

        # ---- bridges ----

        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('foxglove_port'),
                'address': '0.0.0.0',
                'tls': False,
                # 每客户端发送队列上限。10MB 在 WiFi 吞吐跟不上订阅流量时
                # 会积成"几分钟延迟"的陈旧队列(实测); 1MB 让桥主动丢旧帧,
                # 延迟封顶在 ~1 秒级, 画面永远是新鲜的。
                'send_buffer_limit': 1000000,
                'use_compression': False,
                'topic_whitelist': ['.*'],
                'service_whitelist': ['.*'],
                'param_whitelist': ['.*'],
                'capabilities': ['clientPublish', 'parameters', 'parametersSubscribe',
                                 'services', 'connectionGraph', 'assets'],
            }],
        ),

        # 远程查看用的低频图像流 (2Hz)。15fps 压缩流在 2.4G WiFi 上供不起
        # (夜间高增益噪声帧更肥), 订阅端只需要预览帧率 —— 源头节流,
        # live_rerun 默认订这个。需要 ros-jazzy-topic-tools。
        Node(
            package='topic_tools',
            executable='throttle',
            name='viewer_image_throttle',
            output='screen',
            arguments=['messages', '/camera/color/image_raw/compressed',
                       '2.0', '/viewer/color_compressed'],
            # lazy: 没有查看端订阅 /viewer/color_compressed 时, 自动退订
            # 上游 —— 15fps 的 JPEG 编码链路整个休眠, 不白烧 CPU。
            parameters=[{'lazy': True}],
        ),

        # 远程查看用的低频深度流 (2Hz)。为什么用 raw 而不是压缩流:
        #   /camera/depth/image_raw/compressed     -> 只广播、发 0 字节
        #       (compressed_image_transport 编不了 16UC1)
        #   /camera/depth/image_raw/compressedDepth -> 数据有效, 但 PNG 前面有
        #       12 字节 ROS ConfigHeader, Foxglove 解不了 -> 面板黑屏
        # raw 16UC1 是 Foxglove 必定能渲染的格式(还能 hover 读出真实 mm 值)。
        # 代价: 640x480x2B x 2Hz ≈ 10 Mbps —— 但 lazy 保证没人看时一点都不发。
        Node(
            package='topic_tools',
            executable='throttle',
            name='viewer_depth_throttle',
            output='screen',
            arguments=['messages', '/camera/depth/image_raw',
                       '2.0', '/viewer/depth_raw'],
            parameters=[{'lazy': True}],
        ),

        # 云台单目低频预览流 (2Hz, lazy: 没人订阅时零开销)。
        Node(
            package='topic_tools',
            executable='throttle',
            name='viewer_mono_throttle',
            output='screen',
            arguments=['messages', '/mono_cam/image_raw/compressed',
                       '2.0', '/viewer/mono_compressed'],
            parameters=[{'lazy': True}],
        ),

        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            # Force /usr/bin/python3 (system 3.12) -- conda's 3.13 in PATH would
            # mismatch jazzy's rclpy C extension and crash at import.
            prefix='/usr/bin/python3',
            parameters=[{
                'port': LaunchConfiguration('rosbridge_port'),
                'address': '0.0.0.0',
                'max_message_size': 10000000,
                'call_services_in_new_thread': True,
            }],
        ),

        Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('video_port'),
                'address': '0.0.0.0',
                'default_stream_type': 'mjpeg',
            }],
            condition=IfCondition(enable_mobile_spa),
        ),

        # ---- static SPA ----

        ExecuteProcess(
            cmd=[
                '/usr/bin/python3', '-m', 'http.server',
                LaunchConfiguration('spa_port'),
                '--bind', '0.0.0.0',
                '--directory', web_dir,
            ],
            output='screen',
            name='spa_http_server',
            condition=IfCondition(enable_mobile_spa),
        ),
    ])
