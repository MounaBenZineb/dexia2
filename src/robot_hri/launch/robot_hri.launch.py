from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_hri',
            executable='status_monitor',
            name='status_monitor',
            output='screen',
        ),
    ])
