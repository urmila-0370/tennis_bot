"""Runs slam_toolbox (and RViz if you want it). OWNER: Mina.

Needs /scan and odom->base_link from the sim. Gives us /map and map->odom.

Examples:
    # our robot (the default)
    ros2 launch tennis_bot_slam slam.launch.py

    # practicing with the TurtleBot3 house world
    ros2 launch tennis_bot_slam slam.launch.py base_frame:=base_footprint max_laser_range:=3.5

Arguments:
    use_sim_time     true      use /clock from Gazebo
    rviz             true      also opens RViz with config/rviz/slam.rviz
    base_frame       base_link the robot's frame (TurtleBot3 uses base_footprint)
    max_laser_range  12.0      meters; keep it at or below the LiDAR's real range
    params_file      config/slam_toolbox_params.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    share = get_package_share_directory('tennis_bot_slam')

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    base_frame = LaunchConfiguration('base_frame')
    max_laser_range = LaunchConfiguration('max_laser_range')
    params_file = LaunchConfiguration('params_file')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('max_laser_range', default_value='12.0'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'config', 'slam_toolbox_params.yaml')),
    ]

    # in Jazzy slam_toolbox is a lifecycle node, so it does nothing until it's configured and
    # activated. We do both right after it starts. (If your version isn't a lifecycle node
    # these events just get ignored.)
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'base_frame': base_frame,
                'max_laser_range': ParameterValue(max_laser_range, value_type=float),
                'use_lifecycle_manager': False,
            },
        ],
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))

    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam,
        start_state='configuring',
        goal_state='inactive',
        entities=[
            LogInfo(msg='[tennis_bot_slam] activating slam_toolbox'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE,
            )),
        ],
    ))

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(share, 'config', 'rviz', 'slam.rviz')],
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription(args + [slam, configure, activate, rviz_node])
