"""Start navigation, the collector, and temporary fake pickup and storage services. OWNER: Tasneem.

TODO: also start Nav2 (nav2_bringup's navigation_launch.py) with config/nav2_params.yaml.
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # find the Nav2 launch file and tennis bot Nav2 settings
    nav2_share = get_package_share_directory('nav2_bringup')
    config_dir = os.path.join(get_package_share_directory('tennis_bot_navigation'), 'config')
    config = os.path.join(config_dir, 'nav2_params.yaml')
    collector_config = os.path.join(config_dir, 'collector_params.yaml')
    # switches for the fake nodes
    use_fake_pickup = LaunchConfiguration('use_fake_pickup')
    use_fake_storage = LaunchConfiguration('use_fake_storage')
    # start nav2 with the tennis bot settings
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments = {
            'params_file': config,
            'use_sim_time': 'true',
        }.items(),
    )
    # start the ball collection node
    ball_collector = Node(
        package = 'tennis_bot_navigation',
        executable = 'ball_collector',
        output = 'screen',
        parameters = [collector_config],
    )
    # turn vision's /detected_balls into /tennis_balls
    ball_tracker = Node(
        package = 'tennis_bot_navigation',
        executable = 'ball_tracker',
        output = 'screen',
        parameters = [collector_config],
    )
    fake_pickup_server = Node(  # placeholder until the sim's ball_pickup runs in the launch
        package = 'tennis_bot_navigation',
        executable = 'fake_pickup_server',
        output = 'screen',
        parameters = [{'use_sim_time' : True}],
        condition = IfCondition(use_fake_pickup),
    )
    fake_storage_server = Node(  # placeholder until Gazebo bin behavior provides this service
        package = 'tennis_bot_navigation',
        executable = 'fake_storage_server',
        output = 'screen',
        parameters = [{'use_sim_time' : True}],
        condition = IfCondition(use_fake_storage),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_fake_pickup', default_value = 'true'),
        DeclareLaunchArgument('use_fake_storage', default_value = 'true'),
        nav2, ball_tracker, ball_collector,
        fake_pickup_server, fake_storage_server,
    ])