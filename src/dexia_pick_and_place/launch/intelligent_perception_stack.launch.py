"""
Gemini vision + pick_place_node MTC (+ détecteur caméra optionnel).

À lancer **quand** ``move_group`` / pont réel tournent déjà (ex. ``dexia_real_pickplace`` avec
``run_pick_place:=false``). Évite un second ``move_group``.

Paquet ``robot_hri`` : si absent, le nœud détecteur est ignoré même si ``run_detector:=true``.
"""
from __future__ import annotations

import os
from typing import Sequence

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.launch_context import LaunchContext
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_yaml(path: str) -> dict:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _truthy(s: str) -> bool:
    return str(s).strip().lower() in ("1", "true", "yes", "on")


def _opaque_setup(context: LaunchContext) -> Sequence[TimerAction | Node]:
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

    delay_gemini = TimerAction(period=1.0, actions=[gemini_node])
    delay_pick = TimerAction(period=8.0, actions=[pick_place_node])

    out: list[TimerAction | Node] = []

    run_det = _truthy(LaunchConfiguration("run_detector").perform(context))
    if run_det:
        try:
            get_package_share_directory("robot_hri")
            out.append(
                Node(
                    package="robot_hri",
                    executable="object_detector_node",
                    name="object_detector_node",
                    output="screen",
                    parameters=[{"camera_index": LaunchConfiguration("camera_index")}],
                )
            )
        except PackageNotFoundError:
            print(
                "[intelligent_perception_stack] Paquet robot_hri introuvable — "
                "object_detector_node non démarré.",
                flush=True,
            )

    out.extend([delay_gemini, delay_pick])
    return out


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "run_detector",
                default_value="true",
                description="Démarre object_detector_node si robot_hri est installé.",
            ),
            DeclareLaunchArgument("camera_index", default_value="-1"),
            DeclareLaunchArgument(
                "camera_device",
                default_value="",
                description="Ex. /dev/video2 (prioritaire sur camera_index).",
            ),
            DeclareLaunchArgument("model_name", default_value="gemini-robotics-er-1.6-preview"),
            DeclareLaunchArgument("thinking_budget", default_value="0"),
            DeclareLaunchArgument("min_confidence", default_value="0.0"),
            DeclareLaunchArgument("velocity_scaling", default_value="0.25"),
            DeclareLaunchArgument("lift_distance", default_value="0.08"),
            DeclareLaunchArgument(
                "log_raw_response",
                default_value="true",
                description="Afficher la reponse brute Gemini ER dans le terminal du noeud.",
            ),
            DeclareLaunchArgument(
                "raw_log_max_chars",
                default_value="8000",
                description="Longueur max des logs [GEMINI_ER_RAW] / JSON dans le terminal.",
            ),
            DeclareLaunchArgument(
                "request_topic",
                default_value="/gemini_vision_request",
                description="Topic JSON request_id+intent+text (voix / outils).",
            ),
            DeclareLaunchArgument(
                "answer_topic",
                default_value="/gemini_vision_answer",
                description="Topic JSON reponse ER (correle request_id).",
            ),
            OpaqueFunction(function=_opaque_setup),
        ]
    )
