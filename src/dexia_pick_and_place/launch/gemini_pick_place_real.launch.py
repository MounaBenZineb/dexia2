"""
Bras DeXia reel + perception Gemini + pick_place_node (MTC).

Enchaine la stack ``moveit_bridge/dexia_real_pickplace`` (MoveIt, pont trajectoires,
Arduino) sans demarrer ``direct_pick_place_node``, puis lance ``gemini_vision_node`` et
``pick_place_node`` avec la meme URDF / SRDF / OMPL que ``move_group`` reel.

Prerequis : paquets ``moveit_bridge``, ``mtc_tutorial``, ``mon_robot_description`` sourcés.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_yaml(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    bridge_share = get_package_share_directory("moveit_bridge")
    desc_share = get_package_share_directory("mon_robot_description")

    urdf_path = os.path.join(desc_share, "urdf", "robot.urdf")
    with open(urdf_path, encoding="utf-8") as f:
        robot_description = {"robot_description": f.read()}
    srdf_path = os.path.join(bridge_share, "config", "dexia.srdf")
    with open(srdf_path, encoding="utf-8") as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}

    robot_description_kinematics = _load_yaml(os.path.join(bridge_share, "config", "kinematics.yaml"))
    ompl_planning_yaml = _load_yaml(os.path.join(bridge_share, "config", "ompl_planning.yaml"))
    joint_limits_yaml = _load_yaml(os.path.join(bridge_share, "config", "joint_limits.yaml"))

    planning_pipelines = {
        "planning_pipelines": {
            "pipeline_names": ["ompl"],
            "ompl": ompl_planning_yaml,
        },
        "default_planning_pipeline": "ompl",
    }
    ompl_namespace = {"ompl": ompl_planning_yaml}

    # Meme logique que mtc_tutorial/pick_place_demo.launch.py (MoveItCpp / MTC).
    pick_place_moveit_params = [
        robot_description,
        robot_description_semantic,
        {"robot_description_kinematics": robot_description_kinematics},
        planning_pipelines,
        ompl_namespace,
        ompl_planning_yaml,
        {"robot_description_planning": joint_limits_yaml},
        {
            "planning_scene_monitor_options": {"wait_for_initial_state_timeout": 25.0},
            "arm_group": "dexia_arm",
            "gripper_group": "gripper",
            "arm_home_pose": "home",
            "gripper_open_pose": "open",
            "gripper_close_pose": "close",
            "gripper_open_joint_value": 0.0,
            "gripper_close_joint_value": 0.006,
            "base_frame": "base_link",
            "eef_link": "grasp_frame",
            "attach_link": "attach_frame",
            "auto_command": "listen",
            "use_rviz_target_pose": False,
            "wait_for_rviz_target_sec": 0.0,
            "use_planning_scene_tables": False,
            "spawn_all_slots": False,
            "use_sim_time": False,
            "velocity_scaling": LaunchConfiguration("velocity_scaling"),
            "lift_distance": LaunchConfiguration("lift_distance"),
        },
    ]

    real_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_share, "launch", "dexia_real_pickplace.launch.py")
        ),
        launch_arguments=[
            ("use_fake_hardware", "false"),
            ("run_pick_place", "false"),
            ("use_rviz", LaunchConfiguration("use_rviz")),
            ("serial_port", LaunchConfiguration("serial_port")),
            ("dry_run", LaunchConfiguration("dry_run")),
            ("use_gui", LaunchConfiguration("use_gui")),
            ("run_detector", LaunchConfiguration("run_detector")),
            ("camera_index", LaunchConfiguration("camera_index")),
        ],
    )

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
                "log_raw_response": LaunchConfiguration("log_raw_response"),
                "raw_log_max_chars": LaunchConfiguration("raw_log_max_chars"),
                "request_topic": LaunchConfiguration("request_topic"),
                "answer_topic": LaunchConfiguration("answer_topic"),
            }
        ],
    )

    pick_place_node = Node(
        package="mtc_tutorial",
        executable="pick_place_node",
        output="screen",
        parameters=pick_place_moveit_params,
    )

    delay_gemini = TimerAction(
        period=3.0,
        actions=[gemini_node],
    )
    delay_pick = TimerAction(
        period=12.0,
        actions=[pick_place_node],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/ttyACM0",
                description="Port serie Arduino (voir ls /dev/ttyACM*).",
            ),
            DeclareLaunchArgument(
                "dry_run",
                default_value="false",
                description="Si true, le pont Arduino log sans ouvrir le port.",
            ),
            DeclareLaunchArgument("use_gui", default_value="false"),
            DeclareLaunchArgument(
                "run_detector",
                default_value="false",
                description="Lancer object_detector_node (robot_hri) si installe.",
            ),
            DeclareLaunchArgument("camera_index", default_value="-1"),
            DeclareLaunchArgument(
                "camera_device",
                default_value="",
                description="Optionnel : /dev/video0 (prioritaire sur camera_index).",
            ),
            DeclareLaunchArgument("model_name", default_value="gemini-robotics-er-1.6-preview"),
            DeclareLaunchArgument("thinking_budget", default_value="0"),
            DeclareLaunchArgument("min_confidence", default_value="0.0"),
            DeclareLaunchArgument(
                "velocity_scaling",
                default_value="0.25",
                description="Echelle vitesse MTC sur bras reel (prudent).",
            ),
            DeclareLaunchArgument(
                "lift_distance",
                default_value="0.08",
                description="Lift apres grasp (m) — reduire si singularite.",
            ),
            DeclareLaunchArgument(
                "log_raw_response",
                default_value="true",
                description="Logs reponse brute Gemini ER dans le terminal du noeud.",
            ),
            DeclareLaunchArgument("raw_log_max_chars", default_value="8000"),
            DeclareLaunchArgument(
                "request_topic",
                default_value="/gemini_vision_request",
            ),
            DeclareLaunchArgument(
                "answer_topic",
                default_value="/gemini_vision_answer",
            ),
            real_stack,
            delay_gemini,
            delay_pick,
        ]
    )
