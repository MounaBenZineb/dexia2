"""Dexia real stack headless (no RViz/JSP GUI), tuned for hardware safety."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    bridge_share = get_package_share_directory("moveit_bridge")
    base_launch = os.path.join(bridge_share, "launch", "dexia_real_pickplace.launch.py")

    return LaunchDescription(
        [
            DeclareLaunchArgument("run_detector", default_value="false"),
            DeclareLaunchArgument("run_pick_place", default_value="true"),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM2"),
            DeclareLaunchArgument("baudrate", default_value="115200"),
            DeclareLaunchArgument("default_speed", default_value="35"),
            DeclareLaunchArgument("deadband_deg", default_value="0.5"),
            DeclareLaunchArgument("auto_mode", default_value="true"),
            DeclareLaunchArgument("camera_index", default_value="2"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(base_launch),
                launch_arguments={
                    "headless": "true",
                    "use_rviz": "false",
                    "use_gui": "false",
                    "use_fake_hardware": "false",
                    "run_detector": LaunchConfiguration("run_detector"),
                    "run_pick_place": LaunchConfiguration("run_pick_place"),
                    "dry_run": LaunchConfiguration("dry_run"),
                    "serial_port": LaunchConfiguration("serial_port"),
                    "baudrate": LaunchConfiguration("baudrate"),
                    "default_speed": LaunchConfiguration("default_speed"),
                    "deadband_deg": LaunchConfiguration("deadband_deg"),
                    "auto_mode": LaunchConfiguration("auto_mode"),
                    "camera_index": LaunchConfiguration("camera_index"),
                }.items(),
            )
        ]
    )
