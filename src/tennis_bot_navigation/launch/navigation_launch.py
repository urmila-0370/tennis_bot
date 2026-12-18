"""Starts Nav2, the ball collector and the ball tracker. OWNER: Tasneem."""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # find Nav2's launch file and our own settings files
    nav2_share = get_package_share_directory('nav2_bringup')
    config_dir = os.path.join(get_package_share_directory('tennis_bot_navigation'), 'config')
    config = os.path.join(config_dir, 'nav2_params.yaml')
    collector_config = os.path.join(config_dir, 'collector_params.yaml')
    # start Nav2 using our settings
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments = {
            'params_file': config,
            'use_sim_time': 'true',
        }.items(),
    )
    # the node that decides what the robot does
    ball_collector = Node(
        package = 'tennis_bot_navigation',
        executable = 'ball_collector',
        output = 'screen',
        parameters = [collector_config],
    )
    # turns vision's /detected_balls into /tennis_balls
    ball_tracker = Node(
        package = 'tennis_bot_navigation',
        executable = 'ball_tracker',
        output = 'screen',
        parameters = [collector_config],
    )

    return LaunchDescription([
        nav2, ball_tracker, ball_collector,
    ])