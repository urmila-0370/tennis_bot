from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='tennis_bot_vision', executable='ball_detector_node', output='screen'),
    ])
