"""
Stack pick-and-place unifie Dexia (bras reel).

pipeline:=orchestrator (defaut)
  moveit_bridge/dexia_real_pickplace + vision pick_and_place + orchestrateur + pont topics

pipeline:=mtc
  gemini_pick_place_real.launch.py (MTC pick_place_node + gemini_vision_node dexia)

Exemple:
  ros2 launch dexia_pick_and_place dexia_pick_place.launch.py serial_port:=/dev/ttyACM0
  ros2 topic pub -1 /pick_place/command std_msgs/msg/String "{data: marqueur}"
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    dexia_share = get_package_share_directory("dexia_pick_and_place")
    bridge_share = get_package_share_directory("moveit_bridge")
    calib_cfg = os.path.join(bridge_share, "config", "dexia_calibration.yaml")

    pipeline = LaunchConfiguration("pipeline")
    serial_port = LaunchConfiguration("serial_port")
    camera_id = LaunchConfiguration("camera_id")
    camera_device = LaunchConfiguration("camera_device")
    dry_run = LaunchConfiguration("dry_run")
    use_rviz = LaunchConfiguration("use_rviz")
    show_preview = LaunchConfiguration("show_preview")
    use_gemini_live = LaunchConfiguration("use_gemini_live")
    use_voice = LaunchConfiguration("use_voice")
    gemini_live_model = LaunchConfiguration("gemini_live_model")

    is_orchestrator = EqualsSubstitution(pipeline, "orchestrator")
    is_mtc = EqualsSubstitution(pipeline, "mtc")

    orchestrator_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_share, "launch", "dexia_pick_place_vision.launch.py")
        ),
        launch_arguments={
            "serial_port": serial_port,
            "camera_id": camera_id,
            "camera_device": camera_device,
            "dry_run": dry_run,
            "use_rviz": use_rviz,
            "show_preview": show_preview,
            "use_gemini_live": use_gemini_live,
            "use_voice": use_voice,
            "gemini_live_model": gemini_live_model,
            "orchestrator_delay_sec": LaunchConfiguration("orchestrator_delay_sec"),
            "voice_delay_sec": LaunchConfiguration("voice_delay_sec"),
        }.items(),
        condition=IfCondition(is_orchestrator),
    )

    use_topic_bridge = LaunchConfiguration("use_topic_bridge")
    is_bridge = EqualsSubstitution(use_topic_bridge, "true")

    # Apres la pose scan (~6s) pour ne pas interrompre le bras au demarrage.
    topic_bridge = TimerAction(
        period=LaunchConfiguration("topic_bridge_delay_sec"),
        actions=[
            Node(
                package="dexia_pick_and_place",
                executable="pick_place_topic_bridge.py",
                name="pick_place_topic_bridge",
                output="screen",
                condition=IfCondition(is_bridge),
            ),
        ],
    )

    mtc_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(dexia_share, "launch", "gemini_pick_place_real.launch.py")
        ),
        launch_arguments={
            "serial_port": serial_port,
            "camera_index": camera_id,
            "camera_device": camera_device,
            "dry_run": dry_run,
            "use_rviz": use_rviz,
        }.items(),
        condition=IfCondition(is_mtc),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "pipeline",
                default_value="orchestrator",
                description="orchestrator = vision + pick_place_orchestrator | mtc = MTC pick_place_node",
            ),
            DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
            DeclareLaunchArgument("camera_id", default_value="-1"),
            DeclareLaunchArgument("camera_device", default_value=""),
            DeclareLaunchArgument("dry_run", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("show_preview", default_value="true"),
            DeclareLaunchArgument(
                "use_gemini_live",
                default_value="false",
                description="false = snapshot JSON (recommandé) | true = Gemini Live",
            ),
            DeclareLaunchArgument(
                "gemini_live_model",
                default_value="gemini-2.0-flash-live-001",
            ),
            DeclareLaunchArgument(
                "use_voice",
                default_value="false",
                description="Commande vocale Gemini Live (prend X, mets a droite).",
            ),
            DeclareLaunchArgument(
                "voice_delay_sec",
                default_value="10.0",
                description="Delai avant demarrage du micro vocal.",
            ),
            DeclareLaunchArgument("orchestrator_delay_sec", default_value="6.0"),
            DeclareLaunchArgument(
                "use_topic_bridge",
                default_value="true",
                description="Pont /trigger_pick_place -> /pick_place/command (desactiver si crash launch).",
            ),
            DeclareLaunchArgument(
                "topic_bridge_delay_sec",
                default_value="15.0",
                description="Demarrer le pont apres la pose scan (evite arret brusque au boot).",
            ),
            orchestrator_stack,
            topic_bridge,
            mtc_stack,
        ]
    )
