"""Full stack: Dexia MoveIt + real Arduino + Gemini vision + pick-place orchestrator.

Point d'entree unifie recommande: ``ros2 launch dexia_pick_and_place dexia_pick_place.launch.py``
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bridge_share = get_package_share_directory("moveit_bridge")
    pick_share = get_package_share_directory("pick_and_place")

    real_launch = os.path.join(bridge_share, "launch", "dexia_real_pickplace.launch.py")
    vision_launch = os.path.join(pick_share, "launch", "vision.launch.py")
    vision_live_launch = os.path.join(pick_share, "launch", "vision_live.launch.py")
    pick_cfg = os.path.join(bridge_share, "config", "pick_place_config.yaml")
    calib_cfg = os.path.join(bridge_share, "config", "dexia_calibration.yaml")

    serial_port = LaunchConfiguration("serial_port")
    camera_id = LaunchConfiguration("camera_id")
    camera_device = LaunchConfiguration("camera_device")
    dry_run = LaunchConfiguration("dry_run")
    use_rviz = LaunchConfiguration("use_rviz")
    show_preview = LaunchConfiguration("show_preview")
    orchestrator_delay = LaunchConfiguration("orchestrator_delay_sec")
    use_gemini_live = LaunchConfiguration("use_gemini_live")
    use_voice = LaunchConfiguration("use_voice")
    gemini_live_model = LaunchConfiguration("gemini_live_model")
    video_fps = LaunchConfiguration("video_fps")
    detection_interval = LaunchConfiguration("detection_interval")
    voice_delay = LaunchConfiguration("voice_delay_sec")

    dexia_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(real_launch),
        launch_arguments={
            "use_fake_hardware": "false",
            "dry_run": dry_run,
            "use_gui": "false",
            "use_rviz": use_rviz,
            "headless": "true",
            "run_detector": "false",
            "run_pick_place": "false",
            "serial_port": serial_port,
            "startup_arm_home_90": "false",
        }.items(),
    )

    # Live video si use_gemini_live ou use_voice (pipeline vocal complet)
    is_live = PythonExpression(
        ["'", use_gemini_live, "' == 'true' or '", use_voice, "' == 'true'"]
    )

    vision_snapshot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision_launch),
        launch_arguments={
            "camera_id": camera_id,
            "camera_device": camera_device,
            "show_preview": show_preview,
            "analysis_interval": detection_interval,
        }.items(),
        condition=UnlessCondition(is_live),
    )

    vision_live = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision_live_launch),
        launch_arguments={
            "camera_id": camera_id,
            "camera_device": camera_device,
            "show_preview": show_preview,
            "gemini_live_model": gemini_live_model,
            "video_fps": video_fps,
            "detection_interval": detection_interval,
        }.items(),
        condition=IfCondition(is_live),
    )

    orchestrator = TimerAction(
        period=orchestrator_delay,
        actions=[
            Node(
                package="moveit_bridge",
                executable="pick_place_orchestrator_node",
                name="pick_place_orchestrator",
                output="screen",
                parameters=[pick_cfg, calib_cfg],
            ),
        ],
    )

    voice_node = TimerAction(
        period=voice_delay,
        actions=[
            Node(
                package="pick_and_place",
                executable="voice_pick_place_node",
                name="voice_pick_place_node",
                output="screen",
                parameters=[{"gemini_live_model": gemini_live_model}],
                condition=IfCondition(EqualsSubstitution(use_voice, "true")),
            ),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/ttyACM0",
                description="Arduino serial port for real arm.",
            ),
            DeclareLaunchArgument(
                "camera_id",
                default_value="-1",
                description="-1 = auto (USB puis PC). 2 = USB fixe. 0 = webcam PC.",
            ),
            DeclareLaunchArgument(
                "camera_device",
                default_value="",
                description="Ex. /dev/video2 (prioritaire sur camera_id).",
            ),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="false",
                description="Desactive par defaut (pas de RViz pour le bras reel).",
            ),
            DeclareLaunchArgument("show_preview", default_value="true"),
            DeclareLaunchArgument(
                "use_gemini_live",
                default_value="false",
                description="false = snapshot JSON fiable (recommandé) | true = Gemini Live",
            ),
            DeclareLaunchArgument(
                "gemini_live_model",
                default_value="gemini-2.0-flash-live-001",
            ),
            DeclareLaunchArgument("video_fps", default_value="1.0"),
            DeclareLaunchArgument("detection_interval", default_value="8.0"),
            DeclareLaunchArgument(
                "orchestrator_delay_sec",
                default_value="6.0",
                description="Wait for move_group + bridges before starting pick-place.",
            ),
            DeclareLaunchArgument(
                "use_voice",
                default_value="false",
                description="Active Gemini Live audio + commandes vocales pick-place.",
            ),
            DeclareLaunchArgument(
                "voice_delay_sec",
                default_value="10.0",
                description="Demarrer le noeud voix apres scan + vision.",
            ),
            dexia_stack,
            vision_snapshot,
            vision_live,
            orchestrator,
            voice_node,
        ]
    )
