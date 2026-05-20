"""Dexia MoveIt + real trajectory bridge + Arduino + optional camera detector + direct pick-place."""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _load_yaml(path: str) -> dict:
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def generate_launch_description() -> LaunchDescription:
    dexia_desc_dir = get_package_share_directory("mon_robot_description")
    bridge_share = get_package_share_directory("moveit_bridge")

    urdf_path = os.path.join(dexia_desc_dir, "urdf", "robot.urdf")
    srdf_path = os.path.join(bridge_share, "config", "dexia.srdf")
    kinematics_path = os.path.join(bridge_share, "config", "kinematics.yaml")
    ompl_path = os.path.join(bridge_share, "config", "ompl_planning.yaml")
    rviz_config_path = os.path.join(bridge_share, "config", "dexia_moveit.rviz")
    fake_ctrl_path = os.path.join(bridge_share, "config", "fake_controllers.yaml")
    real_ctrl_path = os.path.join(bridge_share, "config", "dexia_real_controllers.yaml")

    with open(urdf_path, encoding="utf-8") as f:
        robot_description = {"robot_description": f.read()}
    with open(srdf_path, encoding="utf-8") as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}

    ompl_config = _load_yaml(ompl_path)
    kinematics_config = {"robot_description_kinematics": _load_yaml(kinematics_path)}

    use_fake = LaunchConfiguration("use_fake_hardware")
    dry_run = LaunchConfiguration("dry_run")
    use_gui = LaunchConfiguration("use_gui")
    use_rviz = LaunchConfiguration("use_rviz")
    headless = LaunchConfiguration("headless")
    run_detector = LaunchConfiguration("run_detector")
    run_pick_place = LaunchConfiguration("run_pick_place")
    serial_port = LaunchConfiguration("serial_port")
    baudrate = LaunchConfiguration("baudrate")
    default_speed = LaunchConfiguration("default_speed")
    deadband_deg = LaunchConfiguration("deadband_deg")
    auto_mode = LaunchConfiguration("auto_mode")
    startup_arm_home_90 = LaunchConfiguration("startup_arm_home_90")
    calib_yaml = os.path.join(bridge_share, "config", "dexia_calibration.yaml")

    # Pre-build both controller dicts for static launch (LaunchService resolves substitutions)
    fake_controller_dict = _load_yaml(fake_ctrl_path)
    real_controller_dict = _load_yaml(real_ctrl_path)

    move_group_common = [
        robot_description,
        robot_description_semantic,
        kinematics_config,
        ompl_config,
        {
            "planning_pipelines": ["ompl"],
            "default_planning_pipeline": "ompl",
            "publish_robot_description": True,
            "publish_robot_description_semantic": True,
            "allow_trajectory_execution": True,
            "capabilities": "move_group/ExecuteTaskSolutionCapability",
        },
        {
            "trajectory_execution.allowed_execution_duration_scaling": 1.2,
            "trajectory_execution.allowed_goal_duration_margin": 0.5,
            "trajectory_execution.allowed_start_tolerance": 0.01,
            "trajectory_execution.execution_duration_monitoring": False,
        },
    ]

    move_group_fake = move_group_common + [fake_controller_dict]
    move_group_real = move_group_common + [real_controller_dict]

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    joint_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[robot_description],
        condition=IfCondition(use_gui),
    )

    move_group_fake_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=move_group_fake,
        condition=IfCondition(use_fake),
    )

    move_group_real_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=move_group_real,
        condition=UnlessCondition(use_fake),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_path],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_config,
            ompl_config,
        ],
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    use_rviz,
                    "' == 'true' and '",
                    headless,
                    "' != 'true'",
                ]
            )
        ),
    )

    traj_bridge = Node(
        package="moveit_bridge",
        executable="dexia_trajectory_bridge_node",
        name="dexia_trajectory_bridge",
        output="screen",
        parameters=[calib_yaml],
        condition=UnlessCondition(use_fake),
    )

    arduino_bridge = Node(
        package="moveit_bridge",
        executable="arduino_bridge_node",
        name="arduino_bridge",
        output="screen",
        parameters=[
            calib_yaml,
            {"dry_run": dry_run},
            {"command_source": "joint_command"},
            {"serial_port": serial_port},
            {"baudrate": baudrate},
            {"default_speed": default_speed},
            {"deadband_deg": deadband_deg},
            {"auto_mode": auto_mode},
            {"startup_arm_home_90": startup_arm_home_90},
        ],
        condition=UnlessCondition(use_fake),
    )

    object_detector = Node(
        package="robot_hri",
        executable="object_detector_node",
        name="object_detector_node",
        output="screen",
        parameters=[
            {"camera_index": LaunchConfiguration("camera_index")},
        ],
        condition=IfCondition(run_detector),
    )

    direct_pick_place = Node(
        package="mtc_tutorial",
        executable="direct_pick_place_node",
        name="direct_pick_place_node",
        output="screen",
        condition=IfCondition(run_pick_place),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_fake_hardware",
                default_value="false",
                description="If true, MoveIt fake controllers (no Arduino / trajectory bridge).",
            ),
            DeclareLaunchArgument(
                "dry_run",
                default_value="false",
                description="Arduino bridge logs serial commands without opening the port.",
            ),
            DeclareLaunchArgument(
                "use_gui",
                default_value="false",
                description="joint_state_publisher_gui (disable when using real trajectory bridge).",
            ),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="If true, force no RViz and no joint_state_publisher_gui.",
            ),
            # Détecteur caméra : exécutable optionnel (paquet robot_hri) — désactivé par défaut.
            DeclareLaunchArgument("run_detector", default_value="false"),
            # pick_place direct : désactivé si binaire absent dans votre build.
            DeclareLaunchArgument("run_pick_place", default_value="false"),
            DeclareLaunchArgument("camera_index", default_value="2"),
            DeclareLaunchArgument(
                "serial_port",
                default_value="/dev/ttyACM2",
                description="Port série Arduino (ex. /dev/ttyACM0 … ACM3).",
            ),
            DeclareLaunchArgument("baudrate", default_value="9600"),
            DeclareLaunchArgument("default_speed", default_value="28"),
            DeclareLaunchArgument("deadband_deg", default_value="0.5"),
            DeclareLaunchArgument("auto_mode", default_value="true"),
            DeclareLaunchArgument(
                "startup_arm_home_90",
                default_value="true",
                description="Si false, ne renvoie pas tous les servos a 90° au boot (evite tremblement).",
            ),
            static_tf_node,
            robot_state_publisher,
            joint_gui,
            move_group_fake_node,
            move_group_real_node,
            traj_bridge,
            arduino_bridge,
            object_detector,
            direct_pick_place,
            rviz_node,
        ]
    )
