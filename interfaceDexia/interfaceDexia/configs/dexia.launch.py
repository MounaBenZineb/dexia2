"""Example ROS 2 launch: robot_state_publisher + RViz (Ubuntu / ROS 2 Humble)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    import os

    here = os.path.dirname(os.path.abspath(__file__))
    urdf_path = os.path.join(here, "dexia_arm.urdf")
    with open(urdf_path, encoding="utf-8") as f:
        robot_description = f.read()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
    )

    return LaunchDescription([robot_state_publisher, rviz])
