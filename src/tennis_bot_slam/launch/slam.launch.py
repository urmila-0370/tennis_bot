"""Run slam_toolbox. OWNER: Mina.

Needs /scan and odom->base_link from the sim. Provides /map and map->odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('tennis_bot_slam')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[os.path.join(share, 'config', 'slam_toolbox_params.yaml')],
    )

    return LaunchDescription([slam])
