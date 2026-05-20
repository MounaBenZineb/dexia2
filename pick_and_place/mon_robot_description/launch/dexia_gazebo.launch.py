"""Launch Dexia URDF in Gazebo Sim (Ignition/GZ)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    dexia_share = get_package_share_directory("mon_robot_description")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    urdf_path = os.path.join(dexia_share, "urdf", "robot.urdf")
    with open(urdf_path, encoding="utf-8") as urdf_file:
        robot_description = {"robot_description": urdf_file.read()}

    declared_arguments = [
        DeclareLaunchArgument("gz_world", default_value="empty.sdf"),
        DeclareLaunchArgument("robot_name", default_value="dexia"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_gazebo_gui", default_value="true"),
        DeclareLaunchArgument("use_joint_state_gui", default_value="false"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("R", default_value="0.0"),
        DeclareLaunchArgument("P", default_value="0.0"),
        DeclareLaunchArgument("Y", default_value="0.0"),
    ]

    resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.join(dexia_share, ".."),
    )

    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": ["-s -r -v 4 ", LaunchConfiguration("gz_world")],
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
    )

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": "-g -v 4",
            "use_sim_time": LaunchConfiguration("use_sim_time"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_gazebo_gui")),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    joint_state_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[robot_description, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
        condition=IfCondition(LaunchConfiguration("use_joint_state_gui")),
    )

    spawn_robot = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=[
                    "-topic",
                    "/robot_description",
                    "-name",
                    LaunchConfiguration("robot_name"),
                    "-allow_renaming",
                    "true",
                    "-x",
                    LaunchConfiguration("x"),
                    "-y",
                    LaunchConfiguration("y"),
                    "-z",
                    LaunchConfiguration("z"),
                    "-R",
                    LaunchConfiguration("R"),
                    "-P",
                    LaunchConfiguration("P"),
                    "-Y",
                    LaunchConfiguration("Y"),
                ],
            )
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [
            resource_path,
            gz_server,
            gz_gui,
            clock_bridge,
            robot_state_publisher,
            joint_state_gui,
            spawn_robot,
        ]
    )
