"""
pick_place_demo.launch.py
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Launch complet : MoveIt2 + MTC + RViz + Controllers
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Usage :
  ros2 launch mtc_tutorial pick_place_demo.launch.py
  ros2 launch mtc_tutorial pick_place_demo.launch.py use_fake_hardware:=false
  ros2 launch mtc_tutorial pick_place_demo.launch.py object_x:=0.35 place_y:=0.30
"""
import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml


def load_file(package_name, file_path):
    pkg_path = FindPackageShare(package_name).find(package_name)
    abs_path = os.path.join(pkg_path, file_path)
    with open(abs_path, "r") as f:
        return f.read()


def load_yaml(package_name, file_path):
    pkg_path = FindPackageShare(package_name).find(package_name)
    abs_path = os.path.join(pkg_path, file_path)
    with open(abs_path, "r") as f:
        return yaml.safe_load(f)


def generate_launch_description():

    # ══════════════════════════════════════════════════════════════
    #  ARGUMENTS DE LANCEMENT
    # ══════════════════════════════════════════════════════════════
    declared_args = [
        DeclareLaunchArgument("use_fake_hardware",  default_value="true",
            description="Utiliser le hardware simulé (fake joints)"),
        DeclareLaunchArgument("robot_description_pkg", default_value="my_robot_description",
            description="Package contenant le URDF/SRDF de ton bras"),
        DeclareLaunchArgument("moveit_config_pkg",  default_value="my_robot_moveit_config",
            description="Package MoveIt config (généré par moveit_setup_assistant)"),
        DeclareLaunchArgument("rviz_config",        default_value="",
            description="Chemin vers fichier .rviz (optionnel)"),
        # Paramètres pick & place
        DeclareLaunchArgument("arm_group",          default_value="arm"),
        DeclareLaunchArgument("gripper_group",      default_value="gripper"),
        DeclareLaunchArgument("arm_home_pose",      default_value="home"),
        DeclareLaunchArgument("gripper_open_pose",  default_value="open"),
        DeclareLaunchArgument("gripper_close_pose", default_value="close"),
        DeclareLaunchArgument("base_frame",         default_value="base_link"),
        DeclareLaunchArgument("eef_link",           default_value="grasp_frame"),
        DeclareLaunchArgument("object_x",           default_value="0.30"),
        DeclareLaunchArgument("object_y",           default_value="0.00"),
        DeclareLaunchArgument("object_z",           default_value="0.05"),
        DeclareLaunchArgument("place_x",            default_value="0.30"),
        DeclareLaunchArgument("place_y",            default_value="0.25"),
        DeclareLaunchArgument("place_z",            default_value="0.10"),
        DeclareLaunchArgument("approach_distance",  default_value="0.10"),
        DeclareLaunchArgument("lift_distance",      default_value="0.15"),
        DeclareLaunchArgument("velocity_scaling",   default_value="0.5"),
        DeclareLaunchArgument("planning_time",      default_value="5.0"),
    ]

    # ══════════════════════════════════════════════════════════════
    #  VARIABLES LaunchConfiguration
    # ══════════════════════════════════════════════════════════════
    use_fake   = LaunchConfiguration("use_fake_hardware")
    moveit_pkg = LaunchConfiguration("moveit_config_pkg")

    # ══════════════════════════════════════════════════════════════
    #  ROBOT DESCRIPTION (URDF xacro → string)
    # ══════════════════════════════════════════════════════════════
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare(LaunchConfiguration("robot_description_pkg")),
            "urdf", "robot.urdf.xacro"
        ]),
        " use_fake_hardware:=", use_fake,
    ])
    robot_description = {"robot_description": robot_description_content}

    # ══════════════════════════════════════════════════════════════
    #  ROBOT SEMANTIC DESCRIPTION (SRDF)
    # ══════════════════════════════════════════════════════════════
    robot_description_semantic_content = Command([
        "cat ",
        PathJoinSubstitution([
            FindPackageShare(moveit_pkg), "config", "robot.srdf"
        ])
    ])
    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    # ══════════════════════════════════════════════════════════════
    #  CONFIG MOVEIT
    # ══════════════════════════════════════════════════════════════
    robot_description_kinematics = PathJoinSubstitution([
        FindPackageShare(moveit_pkg), "config", "kinematics.yaml"
    ])

    ompl_planning_yaml = PathJoinSubstitution([
        FindPackageShare(moveit_pkg), "config", "ompl_planning.yaml"
    ])

    joint_limits_yaml = PathJoinSubstitution([
        FindPackageShare(moveit_pkg), "config", "joint_limits.yaml"
    ])

    moveit_controllers = PathJoinSubstitution([
        FindPackageShare(moveit_pkg), "config", "moveit_controllers.yaml"
    ])

    # ══════════════════════════════════════════════════════════════
    #  NŒUDS
    # ══════════════════════════════════════════════════════════════

    # ── 1. Robot State Publisher ─────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ── 2. MoveIt MoveGroup Node ─────────────────────────────────
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            {"robot_description_kinematics": robot_description_kinematics},
            {"robot_description_planning": {
                "ompl": ompl_planning_yaml,
                "joint_limits": joint_limits_yaml,
            }},
            {"moveit_controller_manager":
                "moveit_simple_controller_manager/MoveItSimpleControllerManager"},
            {"moveit_manage_controllers": True},
            {"trajectory_execution.allowed_execution_duration_scaling": 1.2},
            {"trajectory_execution.allowed_goal_duration_margin": 0.5},
            {"trajectory_execution.allowed_start_tolerance": 0.01},
            {"plan_execution.record_trajectory_state_frequency": 10.0},
            moveit_controllers,
            {"use_sim_time": False},
            {"publish_planning_scene": True},
            {"publish_geometry_updates": True},
            {"publish_state_updates": True},
            {"publish_transforms_updates": True},
            {"monitor_dynamics": False},
        ],
    )

    # ── 3. ROS2 Control ──────────────────────────────────────────
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            robot_description,
            PathJoinSubstitution([
                FindPackageShare(moveit_pkg), "config", "ros2_controllers.yaml"
            ]),
        ],
        condition=UnlessCondition(use_fake),
    )

    # Fake controller manager (simulation)
    fake_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            robot_description,
            PathJoinSubstitution([
                FindPackageShare("mtc_tutorial"), "config", "fake_controllers.yaml"
            ]),
        ],
        condition=IfCondition(use_fake),
    )

    # Spawner des contrôleurs
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_action_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # ── 4. RViz2 ─────────────────────────────────────────────────
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("mtc_tutorial"), "rviz", "pick_place.rviz"
    ])

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            {"robot_description_kinematics": robot_description_kinematics},
        ],
    )

    # ── 5. Nœud MTC Pick & Place ─────────────────────────────────
    pick_place_node = Node(
        package="mtc_tutorial",
        executable="pick_place_demo",
        name="pick_place_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            {"robot_description_kinematics": robot_description_kinematics},
            {
                "arm_group":          LaunchConfiguration("arm_group"),
                "gripper_group":      LaunchConfiguration("gripper_group"),
                "arm_home_pose":      LaunchConfiguration("arm_home_pose"),
                "gripper_open_pose":  LaunchConfiguration("gripper_open_pose"),
                "gripper_close_pose": LaunchConfiguration("gripper_close_pose"),
                "base_frame":         LaunchConfiguration("base_frame"),
                "eef_link":           LaunchConfiguration("eef_link"),
                "object_x":           LaunchConfiguration("object_x"),
                "object_y":           LaunchConfiguration("object_y"),
                "object_z":           LaunchConfiguration("object_z"),
                "place_x":            LaunchConfiguration("place_x"),
                "place_y":            LaunchConfiguration("place_y"),
                "place_z":            LaunchConfiguration("place_z"),
                "approach_distance":  LaunchConfiguration("approach_distance"),
                "lift_distance":      LaunchConfiguration("lift_distance"),
                "velocity_scaling":   LaunchConfiguration("velocity_scaling"),
                "planning_time":      LaunchConfiguration("planning_time"),
            },
        ],
    )

    # ── Démarrage différé : attendre que move_group soit prêt ────
    delayed_pick_place = TimerAction(
        period=8.0,  # secondes d'attente avant de lancer le nœud MTC
        actions=[pick_place_node],
    )

    return LaunchDescription(
        declared_args + [
            robot_state_publisher,
            ros2_control_node,
            fake_control_node,
            joint_state_broadcaster_spawner,
            arm_controller_spawner,
            gripper_controller_spawner,
            move_group_node,
            rviz_node,
            delayed_pick_place,
        ]
    )
