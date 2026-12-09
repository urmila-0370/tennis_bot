"""Start the whole system: simulation, SLAM, vision, navigation.

Everyone adds their part here once it works on its own.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def include(package, launch_file):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def generate_launch_description():
    # TEMPORARILY ADDED TO USE SAVED MAP
    map_yaml = os.path.join(
       get_package_share_directory('tennis_bot_slam'),
       'maps',
       'court.yaml',
    )


    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'localization_launch.py',
           )
       ),
        launch_arguments={
            'map': map_yaml,
            'params_file': os.path.join(
                get_package_share_directory('tennis_bot_navigation'),
                'config',
                'nav2_params.yaml',
            ),
            'use_sim_time': 'True',
        }.items(),
    )


    rviz_config = os.path.join(
        get_package_share_directory('tennis_bot_slam'),
        'config',
        'rviz',
        'slam.rviz',
    )


    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        include('tennis_bot_sim', 'sim.launch.py'),
        # TEMPORARILY COMMENTED OUT TO USE SAVED MAP INSTEAD OF LIVE MAP
        #include('tennis_bot_slam', 'slam.launch.py'),
        localization,
        include('tennis_bot_vision', 'vision.launch.py'),
        include('tennis_bot_navigation', 'navigation_launch.py'),
        rviz,                               # temprorarily added to use saved map
    ])
