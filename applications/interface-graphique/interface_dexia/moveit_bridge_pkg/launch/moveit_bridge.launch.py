"""Launch only the moveit_bridge node (MoveIt stack must already be running)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bridge = Node(
        package="moveit_bridge",
        executable="moveit_bridge_node",
        name="moveit_bridge",
        output="screen",
    )
    return LaunchDescription([bridge])
