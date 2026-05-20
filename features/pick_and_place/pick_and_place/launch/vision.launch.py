from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera_id",
                default_value="-1",
                description="-1=auto. 2=USB fixe. 0=webcam PC.",
            ),
            DeclareLaunchArgument(
                "camera_device",
                default_value="",
                description="Prioritaire : chemin V4L2 ex. /dev/video2",
            ),
            DeclareLaunchArgument("show_preview", default_value="true"),
            DeclareLaunchArgument("analysis_interval", default_value="15.0"),
            Node(
                package="pick_and_place",
                executable="vision_node",
                name="vision_node",
                output="screen",
                parameters=[
                    {
                        "camera_id": LaunchConfiguration("camera_id"),
                        "camera_device": LaunchConfiguration("camera_device"),
                        "show_preview": LaunchConfiguration("show_preview"),
                        "analysis_interval": LaunchConfiguration("analysis_interval"),
                    }
                ],
            ),
        ]
    )
