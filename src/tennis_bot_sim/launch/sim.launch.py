"""Start Gazebo with the tennis court. OWNER: Fabiha.

TODO: spawn the robot from urdf/tennis_bot.urdf.xacro, start ros_gz_bridge so the Gazebo
topics show up in ROS with the names in docs/interfaces.md, start ball_spawner and ball_pickup.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    sim_share = get_package_share_directory('tennis_bot_sim')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = os.path.join(sim_share, 'worlds', 'tennis_court.sdf')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + world}.items(),
    )

    return LaunchDescription([gz_sim])
