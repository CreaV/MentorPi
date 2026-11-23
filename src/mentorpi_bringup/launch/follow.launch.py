"""
Person-following mode launch. Started/stopped by mentorpi_supervisor on
/mode/set {mode: "follow"}, or run directly for debugging:

    ros2 launch mentorpi_bringup follow.launch.py

By default brings up the gimbal monocular camera (/mono_cam/*) on demand so
idle/SLAM modes pay zero extra USB/CPU cost. If base.launch.py was already
started with with_mono_cam:=true, pass start_mono_cam:=false.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('mentorpi_bringup')
    follow_dir = get_package_share_directory('mentorpi_follow')
    default_params = os.path.join(follow_dir, 'config', 'follow_params.yaml')

    start_mono_cam = LaunchConfiguration('start_mono_cam')
    mono_cam_device = LaunchConfiguration('mono_cam_device')
    params_file = LaunchConfiguration('params_file')
    detector_backend = LaunchConfiguration('detector_backend')
    model_path = LaunchConfiguration('model_path')
    run_local_detector = LaunchConfiguration('run_local_detector')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_mono_cam',
            default_value='true',
            description='Launch mono_camera.launch.py inside follow mode (set false if base started it)',
        ),
        DeclareLaunchArgument(
            'mono_cam_device',
            default_value='/dev/mono_cam',
            description='Stable V4L2 device path for the gimbal USB camera',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for detector and follower nodes',
        ),
        DeclareLaunchArgument(
            'detector_backend',
            default_value='auto',
            description='Person detector backend: auto | onnx_yolo | hog',
        ),
        DeclareLaunchArgument(
            'model_path',
            default_value='',
            description='Path to YOLO11n/YOLOv8n ONNX model (empty = fallback to default search/HOG)',
        ),
        DeclareLaunchArgument(
            'run_local_detector',
            default_value='true',
            description='Run person_detector_node on Pi (set false when running detector on LAN GPU server)',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'mono_camera.launch.py')
            ),
            launch_arguments={
                'video_device': mono_cam_device,
            }.items(),
            condition=IfCondition(start_mono_cam),
        ),

        Node(
            package='mentorpi_follow',
            executable='person_detector_node',
            name='person_detector',
            output='screen',
            parameters=[
                params_file,
                {
                    'backend': detector_backend,
                    'model_path': model_path,
                },
            ],
            condition=IfCondition(run_local_detector),
        ),

        Node(
            package='mentorpi_follow',
            executable='person_follower_node',
            name='person_follower',
            output='screen',
            parameters=[params_file],
        ),
    ])
