"""Start navigation, the collector, and temporary fake pickup and storage services. OWNER: Tasneem.

TODO: also start Nav2 (nav2_bringup's navigation_launch.py) with config/nav2_params.yaml.
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # find the Nav2 launch file and tennis bot Nav2 settings
    nav2_share = get_package_share_directory('nav2_bringup')
    config = os.path.join(get_package_share_directory('tennis_bot_navigation'), 'config', 'nav2_params.yaml')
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
    # start the ball collection node and temporary fake services
    ball_collector = Node(
        package = 'tennis_bot_navigation',
        executable = 'ball_collector',
        output = 'screen',
        parameters = [{'use_sim_time' : True}],
    )
    # commenting out to maintain only ONE publisher when running in ternunal
    #fake_ball_publisher = Node( # placeholder until Gazebo pickup behavior provides this service
    #    package = 'tennis_bot_navigation',
    #    executable = 'fake_ball_publisher',
    #    output = 'screen',
    #    parameters = [{'use_sim_time' : True}],
    #)
    fake_pickup_server = Node(  # placeholder until Gazebo pickup behavior provides this service
        package = 'tennis_bot_navigation',
        executable = 'fake_pickup_server',
        output = 'screen',
        parameters = [{'use_sim_time' : True}],
    )
    fake_storage_server = Node(  # placeholder until Gazebo bin behavior provides this service
        package = 'tennis_bot_navigation',
        executable = 'fake_storage_server',
        output = 'screen',
        parameters = [{'use_sim_time' : True}],
    )

    return LaunchDescription([
        nav2, ball_collector, fake_pickup_server, fake_storage_server,
        # Node(package='tennis_bot_navigation', executable='ball_collector', output='screen'),
    ])
