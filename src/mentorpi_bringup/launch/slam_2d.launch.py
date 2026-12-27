"""
2D SLAM mode-only launch. Assumes base.launch.py is already running
(provides /scan, EKF odom TF). Started/stopped by mentorpi_supervisor.

ROS 2 Jazzy slam_toolbox is a LifecycleNode: without explicit CONFIGURE ->
ACTIVATE transitions it stays unconfigured (no /map, no /slam_toolbox/serialize_map).
"""
import os
from launch import LaunchDescription
from launch.actions import EmitEvent, LogInfo, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('mentorpi_bringup')

    slam_node = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            os.path.join(bringup_dir, 'config', 'slam_toolbox_params.yaml'),
            {
                'use_lifecycle_manager': False,
                'use_sim_time': False,
            },
        ],
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[slam_2d] Activating slam_toolbox lifecycle node.'),
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
    )

    return LaunchDescription([
        slam_node,
        configure_event,
        activate_event,
    ])
