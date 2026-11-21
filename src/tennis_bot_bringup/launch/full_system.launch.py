"""Start the whole system: simulation, SLAM, vision, navigation.

Everyone adds their part here once it works on its own.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def include(package, launch_file):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def generate_launch_description():
    return LaunchDescription([
        include('tennis_bot_sim', 'sim.launch.py'),
        include('tennis_bot_slam', 'slam.launch.py'),
        include('tennis_bot_vision', 'vision.launch.py'),
        include('tennis_bot_navigation', 'navigation.launch.py'),
    ])
