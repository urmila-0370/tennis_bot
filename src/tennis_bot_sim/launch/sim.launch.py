"""Launches the tennis court and the robot. OWNER: Fabiha.

It also starts the ball pickup and storage nodes and spawns the random balls.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    sim_share = get_package_share_directory('tennis_bot_sim')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # the tennis court world file
    world = os.path.join(sim_share, 'worlds', 'tennis_court.sdf')

    # the robot xacro file
    robot_xacro = os.path.join(sim_share, 'urdf', 'tennis_bot.urdf.xacro')

    # run xacro to turn it into the robot_description
    robot_description = ParameterValue(
        Command(['xacro ', robot_xacro]),
        value_type=str
    )

    # start Gazebo (-r makes it start running right away)
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r ' + world}.items()
    )

    # publishes the robot description and the TF between its links
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # put the robot in Gazebo (x = -6 keeps it away from the net at x = 0)
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'tennis_bot',
            '-topic', 'robot_description',
            '-x', '-6',
            '-y', '0',
            '-z', '0.05'
        ],
        output='screen'
    )

    # bridge for the Gazebo topics to ROS (the list is in config/bridge.yaml)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(sim_share, 'config', 'bridge.yaml'),
            'use_sim_time': True
        }],
        output='screen'
    )

    # bridge for Gazebo's create and remove services so ROS nodes can spawn and delete balls
    service_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/tennis_court/create@ros_gz_interfaces/srv/SpawnEntity',
            '/world/tennis_court/remove@ros_gz_interfaces/srv/DeleteEntity'
        ],
        output='screen'
    )

    # removes balls the robot drives into, publishes /balls_collected
    # and has the /robot/pickup service
    ball_pickup = Node(
        package='tennis_bot_sim',
        executable='ball_pickup',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # puts a ball in the robot's basket for every ball that gets picked up
    ball_storage = Node(
        package='tennis_bot_sim',
        executable='ball_storage',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # spawns the 5 random balls. It runs once and then exits. We wait
    # 8 seconds first so Gazebo and the service bridge are ready.
    ball_spawner = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='tennis_bot_sim',
                executable='ball_spawner',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        bridge,
        service_bridge,
        ball_pickup,
        ball_storage,
        ball_spawner
    ])