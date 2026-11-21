"""Start navigation. OWNER: Tasneem.

TODO: also start Nav2 (nav2_bringup's navigation_launch.py) with config/nav2_params.yaml.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='tennis_bot_navigation', executable='ball_collector', output='screen'),
    ])
