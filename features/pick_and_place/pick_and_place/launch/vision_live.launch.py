"""Vision Gemini Live — flux vidéo continu (pas images snapshot)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("camera_id", default_value="-1"),
            DeclareLaunchArgument("camera_device", default_value=""),
            DeclareLaunchArgument("show_preview", default_value="true"),
            DeclareLaunchArgument(
                "gemini_live_model",
                default_value="gemini-2.5-flash-preview",
                description="Modèle Live (ex: gemini-2.5-flash-preview, gemini-2.0-flash-live-001)",
            ),
            DeclareLaunchArgument(
                "video_fps",
                default_value="1.0",
                description="FPS envoi vers Gemini Live (~1 recommandé)",
            ),
            DeclareLaunchArgument(
                "detection_interval",
                default_value="8.0",
                description="Secondes entre chaque liste d'objets JSON",
            ),
            Node(
                package="pick_and_place",
                executable="vision_live_node",
                name="vision_live_node",
                output="screen",
                parameters=[
                    {
                        "camera_id": LaunchConfiguration("camera_id"),
                        "camera_device": LaunchConfiguration("camera_device"),
                        "show_preview": LaunchConfiguration("show_preview"),
                        "gemini_live_model": LaunchConfiguration("gemini_live_model"),
                        "video_fps": LaunchConfiguration("video_fps"),
                        "detection_interval": LaunchConfiguration("detection_interval"),
                    }
                ],
            ),
        ]
    )
