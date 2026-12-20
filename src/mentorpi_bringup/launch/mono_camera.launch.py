"""
Monocular USB camera bringup for the 2-DOF PWM pan-tilt gimbal.

Coexists with Orbbec Gemini 2:
  - Gemini 2 owns /camera/{color,depth}/* (USB 3.0, fixed calibrated TF).
  - Mono camera owns /mono_cam/* (USB 2.0, dynamic gimbal TF: mono_cam_optical_frame).
  - Never uses hardcoded /dev/video0 (collides with Gemini 2 UVC nodes); bind
    via /dev/mono_cam (udev rule: scripts/99-mentorpi-cameras.rules) or
    /dev/v4l/by-id/<device>-video-index0.

Dependencies (Pi 5):
  sudo apt install -y ros-jazzy-v4l2-camera ros-jazzy-image-transport-plugins
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _camera_node(context):
    video_device = LaunchConfiguration('video_device')
    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    fps = LaunchConfiguration('fps')
    pixel_format = LaunchConfiguration('pixel_format')
    frame_id = LaunchConfiguration('frame_id')
    camera_info_url = LaunchConfiguration('camera_info_url')

    return [Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='mono_cam_driver',
        namespace='mono_cam',
        output='screen',
        parameters=[{
            'video_device': video_device.perform(context),
            'pixel_format': pixel_format.perform(context),
            'output_encoding': 'bgr8',
            'image_size': [
                int(width.perform(context)),
                int(height.perform(context)),
            ],
            'time_per_frame': [1, int(fps.perform(context))],
            'camera_frame_id': frame_id.perform(context),
            'camera_info_url': camera_info_url.perform(context),
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/mono_cam',
            description='Stable V4L2 device path (/dev/mono_cam or /dev/v4l/by-id/...)',
        ),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('fps', default_value='15'),
        DeclareLaunchArgument(
            'pixel_format',
            default_value='YUYV',
            description='V4L2 pixel format supported by the camera',
        ),
        DeclareLaunchArgument('frame_id', default_value='mono_cam_optical_frame'),
        DeclareLaunchArgument(
            'camera_info_url',
            default_value='',
            description='Optional file:// URL to camera calibration YAML',
        ),

        OpaqueFunction(function=_camera_node),
    ])
