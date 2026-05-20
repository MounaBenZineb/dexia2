"""
Pick-and-place sans Gazebo + perception Gemini Robotics-ER 1.6 (camera USB).

- Demarre la stack MoveIt/ros2_control (mtc_demo.launch.py) avec enable_delayed_pick:=false
  pour ne pas lancer la demo automatique dexia_pick_and_place/mtc_tutorial.
- Demarre mtc_tutorial/pick_place_node en mode ecoute (auto_command:=listen) sur /trigger_pick_place.
- Demarre mtc_tutorial/gemini_vision_node.py qui publie sur /trigger_pick_place apres analyse.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    dexia_share = get_package_share_directory("dexia_pick_and_place")

    use_rviz = DeclareLaunchArgument("use_rviz", default_value="true")
    camera_index = DeclareLaunchArgument(
        "camera_index",
        default_value="-1",
        description="-1 = auto (indices 0..15), sinon index OpenCV entier.",
    )
    camera_device = DeclareLaunchArgument(
        "camera_device",
        default_value="",
        description="Optionnel : chemin V4L2 ex. /dev/video0 (prioritaire sur camera_index).",
    )
    model_name = DeclareLaunchArgument(
        "model_name", default_value="gemini-robotics-er-1.6-preview"
    )
    thinking_budget = DeclareLaunchArgument("thinking_budget", default_value="0")
    min_confidence = DeclareLaunchArgument(
        "min_confidence",
        default_value="0.0",
        description="Seuil minimal de confiance JSON (0..1) avant publication sur /trigger_pick_place.",
    )

    mtc_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(dexia_share, "launch", "mtc_demo.launch.py")
        ),
        launch_arguments=[
            ("use_rviz", LaunchConfiguration("use_rviz")),
            ("enable_delayed_pick", "false"),
        ],
    )

    moveit_config = (
        MoveItConfigsBuilder("custom_arm", package_name="moveit_resources_panda_moveit_config")
        .robot_description(file_path="config/panda.urdf.xacro")
        .robot_description_semantic(file_path="config/custom_arm.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    pick_place_node = Node(
        package="mtc_tutorial",
        executable="pick_place_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "auto_command": "listen",
                "use_rviz_target_pose": False,
                "wait_for_rviz_target_sec": 0.0,
                "use_planning_scene_tables": False,
            },
        ],
    )

    # Laisser move_group + ros2_control + spawners se stabiliser avant pick_place_node.
    delayed_pick_listener = TimerAction(period=8.0, actions=[pick_place_node])

    gemini_node = Node(
        package="dexia_pick_and_place",
        executable="gemini_vision_node.py",
        name="gemini_vision_node",
        output="screen",
        parameters=[
            {
                "camera_index": LaunchConfiguration("camera_index"),
                "camera_device": LaunchConfiguration("camera_device"),
                "model_name": LaunchConfiguration("model_name"),
                "thinking_budget": LaunchConfiguration("thinking_budget"),
                "min_confidence": LaunchConfiguration("min_confidence"),
            }
        ],
    )

    return LaunchDescription(
        [
            use_rviz,
            camera_index,
            camera_device,
            model_name,
            thinking_budget,
            min_confidence,
            mtc_stack,
            delayed_pick_listener,
            gemini_node,
        ]
    )
