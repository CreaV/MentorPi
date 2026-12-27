"""
2D localization mode-only launch. Loads an existing slam_toolbox pose graph.
Assumes base.launch.py is already running.

ROS 2 Jazzy slam_toolbox is a LifecycleNode: emit CONFIGURE -> ACTIVATE
transitions so localization_slam_toolbox_node actually loads the map and
publishes /map + map->odom TF.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('mentorpi_bringup')

    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='/home/pi/maps/my_room',
        description='Path to slam_toolbox .posegraph/.data map (no extension)',
    )

    loc_node = LifecycleNode(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            os.path.join(bringup_dir, 'config', 'slam_toolbox_localization_params.yaml'),
            {
                'map_file_name': LaunchConfiguration('map_file'),
                'use_lifecycle_manager': False,
                'use_sim_time': False,
            },
        ],
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(loc_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=loc_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[loc_2d] Activating slam_toolbox localization lifecycle node.'),
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(loc_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
    )

    return LaunchDescription([
        map_file_arg,
        loc_node,
        configure_event,
        activate_event,
    ])
