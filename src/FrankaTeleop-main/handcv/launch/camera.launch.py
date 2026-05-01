import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _package_exists(package_name):
    try:
        get_package_share_directory(package_name)
        return True
    except PackageNotFoundError:
        return False


def generate_launch_description():
    realsense_available = _package_exists("realsense2_camera")

    launch_actions = [
        DeclareLaunchArgument(
            "use_realsense",
            default_value="true",
            description=(
                "Use RealSense camera when available. "
                "If false, use internal webcam publisher."
            ),
        ),
        DeclareLaunchArgument(
            "webcam_index",
            default_value="0",
            description="Video device index for the internal webcam fallback.",
        ),
    ]

    if realsense_available:
        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory("realsense2_camera"),
                        "launch",
                        "rs_launch.py",
                    )
                ),
                condition=IfCondition(LaunchConfiguration("use_realsense")),
                launch_arguments={
                    "align_depth.enable": "true",
                    "pointcloud.enable": "true",
                    "colorizer.enable": "true",
                    "decimation_filter.enable": "true",
                    "spatial_filter.enable": "true",
                    "temporal_filter.enable": "true",
                    "disparity_filter.enable": "true",
                    "hole_filling_filter.enable": "true",
                    "hdr_merge.enable": "true",
                    "json_file_path": os.path.join(
                        get_package_share_directory("handcv"),
                        "config",
                        "high_density_preset.json",
                    ),
                }.items(),
            )
        )
    else:
        launch_actions.append(
            LogInfo(
                msg=(
                    "[camera.launch] package 'realsense2_camera' not found, "
                    "RealSense mode disabled."
                )
            )
        )

    launch_actions.append(
        Node(
            package="handcv",
            executable="handcv_webcam_camera",
            condition=UnlessCondition(LaunchConfiguration("use_realsense")),
            parameters=[{"camera_index": LaunchConfiguration("webcam_index")}],
            output="screen",
        )
    )
    launch_actions.append(
        LogInfo(
            msg=(
                "[camera.launch] use_realsense:=false -> using internal webcam fallback node."
            )
        )
    )

    launch_actions.append(
        Node(
            package="handcv",
            executable="handcv",
            output="screen",
        )
    )

    return LaunchDescription(launch_actions)
