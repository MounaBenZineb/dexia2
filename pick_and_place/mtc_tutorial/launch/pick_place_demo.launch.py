"""
pick_place_demo.launch.py
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Launch complet : MoveIt2 + MTC + RViz + Controllers
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
Usage :
  ros2 launch mtc_tutorial pick_place_demo.launch.py
  ros2 launch mtc_tutorial pick_place_demo.launch.py use_fake_hardware:=false
  ros2 launch mtc_tutorial pick_place_demo.launch.py pick_table_x:=0.35
  # Avec tables mesh : use_planning_scene_tables:=true ; Z centre cube défaut ~0.140625 (plateau + demi-cube)
"""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Keep runtime package constant to avoid LaunchConfiguration path issues
    # when we need to parse YAML as Python dictionaries.
    moveit_pkg_name = "moveit_resources_panda_moveit_config"
    moveit_pkg_share = get_package_share_directory(moveit_pkg_name)

    # ══════════════════════════════════════════════════════════════
    #  ARGUMENTS DE LANCEMENT
    # ══════════════════════════════════════════════════════════════
    declared_args = [
        DeclareLaunchArgument("use_fake_hardware",  default_value="true",
            description="Utiliser le hardware simulé (fake joints)"),
        DeclareLaunchArgument("robot_description_pkg", default_value="mon_robot_description",
            description="Package contenant le URDF/SRDF de ton bras"),
        DeclareLaunchArgument("moveit_config_pkg",  default_value="moveit_resources_panda_moveit_config",
            description="Package MoveIt config (généré par moveit_setup_assistant)"),
        DeclareLaunchArgument("enable_hri_scene", default_value="false",
            description="Lancer scene_node + hand_camera_sim pour afficher tables et objets"),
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
        DeclareLaunchArgument("attach_link",        default_value="attach_frame",
            description="Lien d'attache de l'objet (grasp_frame = centre fixe entre les doigts)"),
        DeclareLaunchArgument("pick_table_x",       default_value="0.28",
            description="Centre table pick (plus proche du robot → IK plus facile)"),
        DeclareLaunchArgument("pick_table_y",       default_value="0.20"),
        DeclareLaunchArgument(
            "object_x",
            default_value="0.28",
            description="Position X du centre du cube à saisir (base_link)",
        ),
        DeclareLaunchArgument("object_y",           default_value="0.20",
            description="Position Y du centre du cube à saisir (base_link)",
        ),
        DeclareLaunchArgument(
            "object_z",
            default_value="0.140625",
            description="Z centre objet (base_link); défaut = plateau mesh + demi-cube (0.1275+0.0125)",
        ),
        DeclareLaunchArgument("place_table_x",      default_value="0.28"),
        DeclareLaunchArgument("place_table_y",      default_value="-0.20"),
        DeclareLaunchArgument("place_x",            default_value="0.28"),
        DeclareLaunchArgument("place_y",            default_value="-0.20"),
        DeclareLaunchArgument(
            "place_z",
            default_value="0.140625",
            description="Z centre dépôt (base_link); aligné sur object_z pour tables mesh",
        ),
        DeclareLaunchArgument("place_height_offset", default_value="0.015",
            description="Offset vertical applique a la pose de depot pour fiabiliser l'IK"),
        DeclareLaunchArgument("target_object_id",   default_value="cube_red_1",
            description="ID of the object to pick: cube_red_1 | cylinder_green_2 | sphere_blue_3 | box_yellow_4 | cone_magenta_5"),
        DeclareLaunchArgument(
            "use_colored_shape_slots",
            default_value="true",
            description="true: plusieurs objets (boites, cylindres, triangle) + couleurs autour de pick_table; "
            "ordre via /trigger_pick_place avec data=box_red_5 etc.",
        ),
        DeclareLaunchArgument(
            "use_planning_scene_tables",
            default_value="true",
            description="Ajouter tables collision dans applyPlanningScene (false = cubes au sol / sans plateau)",
        ),
        DeclareLaunchArgument(
            "spawn_all_slots",
            default_value="false",
            description="false: affiche seulement l'objet cible (propre). true: affiche tous les objets en meme temps (max 5).",
        ),
        DeclareLaunchArgument("approach_distance",  default_value="0.10"),
        DeclareLaunchArgument(
            "lift_distance",
            default_value="0.10",
            description="Hauteur cartésienne après grasp; réduire si echec lift (bras court / singularité).",
        ),
        DeclareLaunchArgument("velocity_scaling",   default_value="0.5"),
        DeclareLaunchArgument("planning_time",      default_value="10.0"),
        DeclareLaunchArgument(
            "grasp_center_z_offset",
            default_value="0.0",
            description="Offset Z (repère grasp_frame) pour le frame IK ComputeIK / GenerateGraspPose",
        ),
        DeclareLaunchArgument(
            "grasp_center_y_offset",
            default_value="0.0",
            description="Offset Y (repère grasp_frame) pour affiner le centre IK si l’URDF seul ne suffit pas",
        ),
        DeclareLaunchArgument(
            "grasp_goal_bias_x",
            default_value="0.0",
            description="Correction X (base_link) ; 0 si grasp_frame centré sur link_6",
        ),
        DeclareLaunchArgument(
            "grasp_goal_bias_y",
            default_value="0.0",
            description="Correction Y (base_link) sur la cible pick",
        ),
        DeclareLaunchArgument(
            "grasp_goal_bias_z",
            default_value="0.0",
            description="Correction Z (base_link) sur la cible MoveTo fallback",
        ),
        DeclareLaunchArgument(
            "grasp_ik_parent_link",
            default_value="",
            description="Obsolète : ignoré (tip IK = eef_link / grasp_frame). Laisser vide.",
        ),
        DeclareLaunchArgument(
            "tcp_tool_frame",
            default_value="",
            description="Nom du lien TCP dans l’URDF ; vide = eef_link (multi-outils sans recompiler).",
        ),
        DeclareLaunchArgument(
            "tcp_warn_if_joint_not_fixed",
            default_value="true",
            description="Si true, WARN si le joint parent du TCP n’est pas FIXED.",
        ),
        DeclareLaunchArgument(
            "tcp_tool_frame_required",
            default_value="false",
            description="Si true, tcp_tool_frame doit être renseigné explicitement (sinon erreur au build tâche).",
        ),
        DeclareLaunchArgument(
            "use_rviz_target_pose",
            default_value="true",
            description="Utiliser la cible cliquee dans RViz (/clicked_point ou /goal_pose) pour positionner l'objet",
        ),
        DeclareLaunchArgument(
            "wait_for_rviz_target_sec",
            default_value="0.0",
            description="Temps d'attente max pour un clic RViz avant d'utiliser object_x/object_y",
        ),
        DeclareLaunchArgument("command",            default_value="run",
            description="Mode d'exécution : 'run' (auto) ou 'listen' (attend trigger)"),
        DeclareLaunchArgument("use_rviz",           default_value="true",
            description="Lancer RViz (false pour test headless / CI)"),
        DeclareLaunchArgument(
            "force_motion_on_failure",
            default_value="false",
            description="Si MTC echoue, tenter un mouvement de debug bras uniquement (sans teleportation objet)",
        ),
    ]

    # ══════════════════════════════════════════════════════════════
    #  VARIABLES LaunchConfiguration
    # ══════════════════════════════════════════════════════════════
    use_fake = LaunchConfiguration("use_fake_hardware")
    moveit_pkg = LaunchConfiguration("moveit_config_pkg")
    enable_hri_scene = LaunchConfiguration("enable_hri_scene")

    # ══════════════════════════════════════════════════════════════
    #  ROBOT DESCRIPTION (URDF xacro → string)
    # ══════════════════════════════════════════════════════════════
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([
            FindPackageShare(LaunchConfiguration("moveit_config_pkg")),
            "config", "panda.urdf.xacro"
        ]),
        " initial_positions_file:=",
        PathJoinSubstitution([
            FindPackageShare(moveit_pkg), "config", "initial_positions.yaml"
        ]),
        " ros2_control_hardware_type:=mock_components",
    ])
    # launch_ros tente sinon de parser robot_description en YAML (échec avec xacro/cat).
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # ══════════════════════════════════════════════════════════════
    #  ROBOT SEMANTIC DESCRIPTION (SRDF)
    # ══════════════════════════════════════════════════════════════
    robot_description_semantic_content = Command([
        "cat ",
        PathJoinSubstitution([
            FindPackageShare(moveit_pkg), "config", "custom_arm.srdf"
        ])
    ])
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(robot_description_semantic_content, value_type=str)
    }

    # ══════════════════════════════════════════════════════════════
    #  CONFIG MOVEIT
    # ══════════════════════════════════════════════════════════════
    with open(os.path.join(moveit_pkg_share, "config", "kinematics.yaml"), "r", encoding="utf-8") as f:
        robot_description_kinematics = yaml.safe_load(f)
    # Pick vertical : l'IK 6D (GenerateGraspPose + KDL) échouait souvent sur custom_arm.
    if isinstance(robot_description_kinematics, dict) and "arm" in robot_description_kinematics:
        arm_k = robot_description_kinematics["arm"]
        if isinstance(arm_k, dict):
            arm_k["position_only_ik"] = True
            arm_k["kinematics_solver_attempts"] = max(int(arm_k.get("kinematics_solver_attempts", 40)), 80)
    with open(os.path.join(moveit_pkg_share, "config", "ompl_planning.yaml"), "r", encoding="utf-8") as f:
        ompl_planning_yaml = yaml.safe_load(f)
    with open(os.path.join(moveit_pkg_share, "config", "joint_limits.yaml"), "r", encoding="utf-8") as f:
        joint_limits_yaml = yaml.safe_load(f)

    # MoveItCpp (MTC / pick_place_node) attend planning_pipelines.<name>.* — pas le YAML plat seul.
    planning_pipelines = {
        "planning_pipelines": {
            "pipeline_names": ["ompl"],
            "ompl": ompl_planning_yaml,
        },
        "default_planning_pipeline": "ompl",
    }
    # Compat: certains composants lisent encore ompl.* directement.
    ompl_namespace = {"ompl": ompl_planning_yaml}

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
        parameters=[
            robot_description,
            {"use_sim_time": False},
            {"ignore_timestamp": True},
        ],
    )

    static_tf_world_to_base = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_world_to_base",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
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
            planning_pipelines,
            ompl_namespace,
            ompl_planning_yaml,
            {"robot_description_planning": joint_limits_yaml},
            {"moveit_controller_manager":
                "moveit_simple_controller_manager/MoveItSimpleControllerManager"},
            # Les spawners ci-dessous gerent l'activation, evite les conflits de gestion.
            {"moveit_manage_controllers": False},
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
            {"capabilities": "move_group/ExecuteTaskSolutionCapability"},
        ],
    )

    # ── 3. ROS2 Control ──────────────────────────────────────────
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            robot_description,
            {"use_sim_time": False},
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
            {"use_sim_time": False},
            PathJoinSubstitution([
                FindPackageShare(moveit_pkg), "config", "ros2_controllers.yaml"
            ]),
        ],
        condition=IfCondition(use_fake),
    )

    # Sequence explicite des spawners: plus robuste que l'activation implicite.
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )
    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    # ── 4. RViz2 ─────────────────────────────────────────────────
    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("mtc_tutorial"), "rviz", "pick_place.rviz"
    ])

    rviz_env = {
        "QT_QPA_PLATFORM": "xcb",
        "LIBGL_ALWAYS_SOFTWARE": "1",
        # Clean snap-injected env vars (common when terminal comes from snap VSCode),
        # otherwise rviz2 can load /snap/core20 libpthread and crash with GLIBC_PRIVATE.
        "SNAP": "",
        "SNAP_NAME": "",
        "SNAP_INSTANCE_NAME": "",
        "SNAP_LIBRARY_PATH": "",
        "SNAP_COOKIE": "",
        "SNAP_CONTEXT": "",
        "SNAP_USER_COMMON": "",
        "SNAP_USER_DATA": "",
        "SNAP_DATA": "",
        "SNAP_COMMON": "",
        "SNAP_REAL_HOME": "",
        "SNAP_EUID": "",
        "SNAP_UID": "",
        "GTK_PATH": "",
        "GTK_EXE_PREFIX": "",
        "GTK_MODULES": "",
        "LD_PRELOAD": "",
    }
    ld_library_path = os.environ.get("LD_LIBRARY_PATH", "")
    if ld_library_path:
        blocked_prefixes = (
            "/snap/core20/current/lib/x86_64-linux-gnu",
            "/snap/core22/current/lib/x86_64-linux-gnu",
        )
        clean_ld_library_path = ":".join(
            entry
            for entry in ld_library_path.split(":")
            if entry and not entry.startswith(blocked_prefixes)
        )
        if clean_ld_library_path:
            rviz_env["LD_LIBRARY_PATH"] = clean_ld_library_path

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        additional_env=rviz_env,
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            {"robot_description_kinematics": robot_description_kinematics},
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # ── 4b. Scene HRI (tables + cubes + image main) ─────────────
    scene_node = Node(
        package="robot_hri",
        executable="scene_node",
        output="screen",
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(enable_hri_scene),
    )
    hand_camera_sim_node = Node(
        package="robot_hri",
        executable="hand_camera_sim",
        name="hand_camera_sim",
        output="screen",
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(enable_hri_scene),
    )

    # ── 5. Nœud MTC Pick & Place ─────────────────────────────────
    pick_place_node = Node(
        package="mtc_tutorial",
        executable="pick_place_node",
        name="pick_place_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            {"robot_description_kinematics": robot_description_kinematics},
            planning_pipelines,
            ompl_namespace,
            ompl_planning_yaml,
            {"robot_description_planning": joint_limits_yaml},
            {
                "planning_scene_monitor_options": {
                    "wait_for_initial_state_timeout": 15.0,
                },
                "arm_group":          LaunchConfiguration("arm_group"),
                "gripper_group":      LaunchConfiguration("gripper_group"),
                "arm_home_pose":      LaunchConfiguration("arm_home_pose"),
                "gripper_open_pose":  LaunchConfiguration("gripper_open_pose"),
                "gripper_close_pose": LaunchConfiguration("gripper_close_pose"),
                "base_frame":         LaunchConfiguration("base_frame"),
                "eef_link":           LaunchConfiguration("eef_link"),
                "attach_link":        LaunchConfiguration("attach_link"),
                "pick_table_x":       LaunchConfiguration("pick_table_x"),
                "pick_table_y":       LaunchConfiguration("pick_table_y"),
                "object_x":           LaunchConfiguration("object_x"),
                "object_y":           LaunchConfiguration("object_y"),
                "place_table_x":      LaunchConfiguration("place_table_x"),
                "place_table_y":      LaunchConfiguration("place_table_y"),
                "object_z":           LaunchConfiguration("object_z"),
                "place_x":            LaunchConfiguration("place_x"),
                "place_y":            LaunchConfiguration("place_y"),
                "place_z":            LaunchConfiguration("place_z"),
                "place_height_offset": LaunchConfiguration("place_height_offset"),
                "approach_distance":  LaunchConfiguration("approach_distance"),
                "lift_distance":      LaunchConfiguration("lift_distance"),
                "velocity_scaling":   LaunchConfiguration("velocity_scaling"),
                "planning_time":      LaunchConfiguration("planning_time"),
                "grasp_center_z_offset": LaunchConfiguration("grasp_center_z_offset"),
                "grasp_center_y_offset": LaunchConfiguration("grasp_center_y_offset"),
                "grasp_goal_bias_x": LaunchConfiguration("grasp_goal_bias_x"),
                "grasp_goal_bias_y": LaunchConfiguration("grasp_goal_bias_y"),
                "grasp_goal_bias_z": LaunchConfiguration("grasp_goal_bias_z"),
                "grasp_ik_parent_link": LaunchConfiguration("grasp_ik_parent_link"),
                "grasp_ik_tool_tune_roll": 0.0,
                "grasp_ik_tool_tune_pitch": 0.0,
                "grasp_ik_tool_tune_yaw": 0.0,
                "tcp_tool_frame": LaunchConfiguration("tcp_tool_frame"),
                "tcp_tool_frame_required": LaunchConfiguration("tcp_tool_frame_required"),
                "tcp_warn_if_joint_not_fixed": LaunchConfiguration("tcp_warn_if_joint_not_fixed"),
                "target_object_id":   LaunchConfiguration("target_object_id"),
                "use_colored_shape_slots": LaunchConfiguration("use_colored_shape_slots"),
                "spawn_all_slots": LaunchConfiguration("spawn_all_slots"),
                "use_planning_scene_tables": LaunchConfiguration("use_planning_scene_tables"),
                "use_rviz_target_pose": LaunchConfiguration("use_rviz_target_pose"),
                "wait_for_rviz_target_sec": LaunchConfiguration("wait_for_rviz_target_sec"),
                "force_motion_on_failure": LaunchConfiguration("force_motion_on_failure"),
                # Auto trigger so the arm plans/executed without manual topic pub
                "auto_command":       LaunchConfiguration("command"),
                "auto_command_delay_sec": 3.0,
                "use_sim_time": False,
            },
        ],
    )

    # ── Démarrage différé : move_group + contrôleurs + scène après applyCollisionObjects ────
    delayed_pick_place = TimerAction(
        period=5.0,
        actions=[pick_place_node],
    )

    # Délai pour laisser controller_manager initialiser le hardware mock.
    delayed_spawners = TimerAction(
        period=5.5,
        actions=[joint_state_broadcaster_spawner],
    )
    start_arm_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )
    
    return LaunchDescription(
        declared_args + [
            robot_state_publisher,
            static_tf_world_to_base,
            ros2_control_node,
            fake_control_node,
            move_group_node,
            rviz_node,
            scene_node,
            hand_camera_sim_node,
            delayed_spawners,
            start_arm_after_jsb,
            delayed_pick_place,
        ]
    )
