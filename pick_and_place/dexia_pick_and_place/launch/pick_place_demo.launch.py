import os
import textwrap
import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _load_yaml(path: str):
    with open(path, encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _rviz_sanitized_env():
    """Avoid snap-injected GLIBC conflicts when launching RViz."""
    env = {
        "QT_QPA_PLATFORM": "xcb",
        "LIBGL_ALWAYS_SOFTWARE": "1",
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
        clean_ld_library_path = ":".join(
            entry
            for entry in ld_library_path.split(":")
            if entry and "/snap/" not in entry
        )
        if clean_ld_library_path:
            env["LD_LIBRARY_PATH"] = clean_ld_library_path

    return env


def _controller_activation_script(controller_names, ros2_controllers_path):
    return textwrap.dedent(
        """
        import sys
        import time

        import rclpy
        from rclpy.node import Node

        from controller_manager import (
            configure_controller,
            list_controllers,
            load_controller,
            set_controller_parameters_from_param_files,
            switch_controllers,
        )
        from controller_manager.controller_manager_services import ServiceNotFoundError

        CONTROLLERS = %s
        PARAM_FILE = %r
        CONTROLLER_MANAGER = "/controller_manager"
        MAX_ATTEMPTS = 60
        SERVICE_TIMEOUT = 5.0
        CALL_TIMEOUT = 10.0
        SWITCH_TIMEOUT = 5.0


        def _read_states(node):
            response = list_controllers(
                node,
                CONTROLLER_MANAGER,
                SERVICE_TIMEOUT,
                CALL_TIMEOUT,
            )
            return {controller.name: controller.state for controller in response.controller}


        def main():
            rclpy.init()
            node = Node("dexia_controller_activator")
            try:
                for attempt in range(1, MAX_ATTEMPTS + 1):
                    try:
                        states = _read_states(node)
                    except ServiceNotFoundError:
                        node.get_logger().info("Controller manager not ready yet, retrying...")
                        time.sleep(1.0)
                        continue
                    except RuntimeError as exc:
                        node.get_logger().warn(f"Controller discovery transient failure: {exc}")
                        time.sleep(1.0)
                        continue

                    summary = ", ".join(
                        f"{name}={states.get(name, 'missing')}" for name in CONTROLLERS
                    )
                    node.get_logger().info(
                        f"Controller activation attempt {attempt}: {summary}"
                    )

                    recheck_after_state_change = False
                    for name in CONTROLLERS:
                        state = states.get(name)
                        if state is None:
                            if not set_controller_parameters_from_param_files(
                                node,
                                CONTROLLER_MANAGER,
                                name,
                                [PARAM_FILE],
                                "/",
                            ):
                                node.get_logger().warn(
                                    f"Failed to push params for missing controller {name}, will retry"
                                )
                                recheck_after_state_change = True
                                break
                            result = load_controller(
                                node,
                                CONTROLLER_MANAGER,
                                name,
                                SERVICE_TIMEOUT,
                                CALL_TIMEOUT,
                            )
                            if not result.ok:
                                node.get_logger().warn(
                                    f"Failed to load missing controller {name}, will retry"
                                )
                                recheck_after_state_change = True
                                break
                            node.get_logger().info(f"Loaded missing controller {name}")
                            recheck_after_state_change = True
                            continue

                        if state == "unconfigured":
                            result = configure_controller(
                                node,
                                CONTROLLER_MANAGER,
                                name,
                                SERVICE_TIMEOUT,
                                CALL_TIMEOUT,
                            )
                            if not result.ok:
                                node.get_logger().warn(
                                    f"Failed to configure {name}, will retry"
                                )
                                recheck_after_state_change = True
                                break
                            node.get_logger().info(f"Configured {name}")
                            recheck_after_state_change = True

                    if recheck_after_state_change:
                        time.sleep(1.0)
                        continue

                    inactive = [name for name in CONTROLLERS if states[name] == "inactive"]
                    if inactive:
                        result = switch_controllers(
                            node,
                            CONTROLLER_MANAGER,
                            [],
                            inactive,
                            True,
                            True,
                            SWITCH_TIMEOUT,
                            CALL_TIMEOUT,
                        )
                        if not result.ok:
                            node.get_logger().warn(
                                f"Failed to activate {inactive}, will retry"
                            )
                            time.sleep(1.0)
                            continue
                        node.get_logger().info(
                            f"Activated controllers: {', '.join(inactive)}"
                        )
                        time.sleep(0.5)
                        continue

                    if all(states[name] == "active" for name in CONTROLLERS):
                        node.get_logger().info(
                            "All requested controllers are active."
                        )
                        return 0

                    unexpected = ", ".join(
                        f"{name}={states[name]}" for name in CONTROLLERS
                    )
                    node.get_logger().warn(
                        f"Unexpected controller states, retrying: {unexpected}"
                    )
                    time.sleep(1.0)

                node.get_logger().error(
                    "Timed out while waiting for arm/gripper controllers to become active. "
                    "Keeping the activator alive so pick-place does not start without motion."
                )
                while rclpy.ok():
                    time.sleep(5.0)
                return 1
            finally:
                node.destroy_node()
                rclpy.shutdown()


        if __name__ == "__main__":
            sys.exit(main())
        """
        % (repr(controller_names), ros2_controllers_path)
    )


def generate_launch_description() -> LaunchDescription:
    dexia_desc_share = get_package_share_directory("mon_robot_description")
    moveit_share = get_package_share_directory("moveit_resources_panda_moveit_config")
    pick_place_share = get_package_share_directory("dexia_pick_and_place")
    try:
        ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    except PackageNotFoundError as exc:
        raise PackageNotFoundError(
            "pick_place_demo.launch.py requires Gazebo Harmonic / ros_gz (package 'ros_gz_sim'). "
            "On Ubuntu 22.04 + ROS 2 Humble install e.g.:\n"
            "  sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces\n"
            "For MoveIt + fake hardware without Gazebo, use instead:\n"
            "  ros2 launch dexia_pick_and_place mtc_demo.launch.py\n"
        ) from exc
    try:
        ur_gazebo_share = get_package_share_directory("ur_gazebo")
        default_gz_world = os.path.join(ur_gazebo_share, "worlds", "pick_and_place_demo.world")
        default_world_name = "default"
    except PackageNotFoundError:
        default_gz_world = "empty.sdf"
        default_world_name = "empty"

    urdf_path = os.path.join(dexia_desc_share, "urdf", "robot.urdf")
    srdf_path = os.path.join(moveit_share, "config", "custom_arm.srdf")
    kinematics_path = os.path.join(moveit_share, "config", "kinematics.yaml")
    ompl_path = os.path.join(moveit_share, "config", "ompl_planning.yaml")
    joint_limits_path = os.path.join(moveit_share, "config", "joint_limits.yaml")
    ros2_controllers_path = os.path.join(moveit_share, "config", "ros2_controllers.yaml")
    moveit_controllers_path = os.path.join(moveit_share, "config", "moveit_controllers.yaml")
    rviz_config_path = os.path.join(pick_place_share, "launch", "mtc.rviz")
    gazebo_gui_config_path = os.path.join(pick_place_share, "config", "gazebo_gui.config")

    with open(urdf_path, encoding="utf-8") as urdf_file:
        urdf_xml = urdf_file.read()
    urdf_xml = urdf_xml.replace("__ROS2_CONTROLLERS_FILE__", ros2_controllers_path)
    robot_description = {"robot_description": urdf_xml}
    with open(srdf_path, encoding="utf-8") as srdf_file:
        robot_description_semantic = {"robot_description_semantic": srdf_file.read()}

    kinematics_yaml = _load_yaml(kinematics_path)
    if isinstance(kinematics_yaml, dict) and "arm" in kinematics_yaml and isinstance(kinematics_yaml["arm"], dict):
        # This custom arm remains more solvable with position-only IK. We keep that
        # robustness, but the C++ direct picker now scores the returned branches
        # much more strictly so the selected posture still has to resemble a real
        # grasp by the joint_7 gripper.
        kinematics_yaml["arm"]["position_only_ik"] = True
        kinematics_yaml["arm"]["kinematics_solver_attempts"] = max(
            int(kinematics_yaml["arm"].get("kinematics_solver_attempts", 40)),
            120,
        )
    ompl_yaml = _load_yaml(ompl_path)
    joint_limits_yaml = _load_yaml(joint_limits_path)
    ros2_controllers_yaml = _load_yaml(ros2_controllers_path) or {}

    controller_manager_params = {}
    if isinstance(ros2_controllers_yaml, dict):
        controller_manager_params = (
            ros2_controllers_yaml.get("controller_manager", {}).get("ros__parameters", {}) or {}
        )
    has_gripper_controller_type = bool(
        controller_manager_params.get("gripper_controller", {}).get("type")
        if isinstance(controller_manager_params.get("gripper_controller"), dict)
        else False
    )

    robot_description_kinematics = {"robot_description_kinematics": kinematics_yaml}

    planning_pipelines = {
        "planning_pipelines": {
            "pipeline_names": ["ompl"],
            "ompl": ompl_yaml,
        },
        "default_planning_pipeline": "ompl",
    }
    ompl_namespace = {"ompl": ompl_yaml}

    robot_description_planning = {
        "robot_description_planning": joint_limits_yaml.get("joint_limits", joint_limits_yaml)
    }

    declared_arguments = [
        DeclareLaunchArgument(
            "gz_world",
            default_value=default_gz_world,
            description="World file passed to gz_sim (absolute path or Gazebo resource like empty.sdf).",
        ),
        DeclareLaunchArgument("world_name", default_value=default_world_name),
        DeclareLaunchArgument("robot_name", default_value="dexia"),
        DeclareLaunchArgument("use_gazebo_gui", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "sanitize_rviz_ld_path",
            default_value="true",
            description="Remove /snap paths from RViz LD_LIBRARY_PATH to avoid GLIBC symbol conflicts.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("R", default_value="0.0"),
        DeclareLaunchArgument("P", default_value="0.0"),
        DeclareLaunchArgument("Y", default_value="0.0"),
        # Put object straight in front of the arm (base_link frame) for easier pick.
        DeclareLaunchArgument("object_x", default_value="0.24"),
        DeclareLaunchArgument("object_y", default_value="0.00"),
        # Cylinder center height; with default h=0.12 this keeps it resting on ground.
        DeclareLaunchArgument("object_z", default_value="0.06"),
        DeclareLaunchArgument("object_size", default_value="0.04"),
        DeclareLaunchArgument("object_shape", default_value="cylinder"),
        DeclareLaunchArgument("object_radius", default_value="0.020"),
        DeclareLaunchArgument("object_height", default_value="0.12"),
        # Keep place target in front/side of the robot to make MTC solve reliably.
        DeclareLaunchArgument("place_x", default_value="0.22"),
        DeclareLaunchArgument("place_y", default_value="-0.18"),
        DeclareLaunchArgument("place_z", default_value="0.06"),
        DeclareLaunchArgument(
            "max_solutions",
            default_value="3",
            description="Plan 3 full MTC solutions, then execute the best one.",
        ),
        DeclareLaunchArgument(
            "execution_mode",
            default_value="direct",
            description="direct: publish controller trajectories for Gazebo demo; mtc: use full MTC planning.",
        ),
        DeclareLaunchArgument(
            "direct_pick_yaw",
            default_value="0.0",
            description="Base joint angle used by the direct Gazebo demo to face the object.",
        ),
        DeclareLaunchArgument(
            "direct_place_yaw",
            default_value="-0.85",
            description="Base joint angle used by the direct Gazebo demo to face the drop zone.",
        ),
        DeclareLaunchArgument("cartesian_step_size", default_value="0.001"),
        DeclareLaunchArgument("jump_threshold", default_value="0.0"),
        DeclareLaunchArgument("approach_min", default_value="0.04"),
        DeclareLaunchArgument("approach_max", default_value="0.12"),
        DeclareLaunchArgument("lift_min", default_value="0.04"),
        DeclareLaunchArgument("lift_max", default_value="0.12"),
        DeclareLaunchArgument("retreat_min", default_value="0.04"),
        DeclareLaunchArgument("retreat_max", default_value="0.12"),
        DeclareLaunchArgument("grasp_offset_x", default_value="0.00"),
        DeclareLaunchArgument("grasp_offset_y", default_value="0.00"),
        DeclareLaunchArgument("grasp_offset_z", default_value="0.00"),
        DeclareLaunchArgument("enable_gazebo_physical_attach", default_value="true"),
        DeclareLaunchArgument("gazebo_object_name", default_value="red_cylinder"),
        DeclareLaunchArgument("gazebo_attach_link", default_value="grasp_frame"),
        # Require the gripper to be physically near the object before Gazebo attaches it.
        DeclareLaunchArgument("gazebo_attach_distance_threshold", default_value="0.06"),
        # With contact-rich grasp, fingers may stop before 0.01; keep a wider latch threshold.
        DeclareLaunchArgument("gazebo_close_threshold", default_value="0.0192"),
        DeclareLaunchArgument("gazebo_open_threshold", default_value="0.0198"),
        DeclareLaunchArgument("gazebo_follow_rate_hz", default_value="60.0"),
    ]

    resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.join(dexia_desc_share, ".."),
    )

    # Run Gazebo server and GUI as separate processes. In this workspace, the
    # combined server+GUI mode can occasionally open a white / empty scene even
    # though the simulation and robot are alive in the background.
    gz_sim_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": ["-s -r -v 3 ", LaunchConfiguration("gz_world")],
        }.items(),
    )

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
        launch_arguments={
            "gz_args": f"-g -v 3 --gui-config {gazebo_gui_config_path}",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_gazebo_gui")),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )

    spawn_robot_node = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world",
            LaunchConfiguration("world_name"),
            "-topic",
            "/robot_description",
            "-name",
            LaunchConfiguration("robot_name"),
            "-allow_renaming",
            "true",
            "-x",
            LaunchConfiguration("x"),
            "-y",
            LaunchConfiguration("y"),
            "-z",
            LaunchConfiguration("z"),
            "-R",
            LaunchConfiguration("R"),
            "-P",
            LaunchConfiguration("P"),
            "-Y",
            LaunchConfiguration("Y"),
        ],
    )
    spawn_robot = TimerAction(
        period=3.0,
        actions=[spawn_robot_node],
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines,
            ompl_namespace,
            ompl_yaml,
            robot_description_planning,
            moveit_controllers_path,
            {
                "planning_plugin": "ompl_interface/OMPLPlanner",
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "allow_trajectory_execution": True,
                "moveit_manage_controllers": False,
                "publish_robot_description": True,
                "publish_robot_description_semantic": True,
                "trajectory_execution.allowed_execution_duration_scaling": 1.2,
                "trajectory_execution.allowed_goal_duration_margin": 0.5,
                "trajectory_execution.allowed_start_tolerance": 0.01,
                "trajectory_execution.execution_duration_monitoring": False,
                "capabilities": "move_group/ExecuteTaskSolutionCapability",
            },
        ],
    )

    rviz_node_sanitized = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_path],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            ompl_yaml,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        additional_env=_rviz_sanitized_env(),
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("use_rviz"),
                    "' == 'true' and '",
                    LaunchConfiguration("sanitize_rviz_ld_path"),
                    "' == 'true'",
                ]
            )
        ),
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
            robot_description_kinematics,
            ompl_yaml,
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("use_rviz"),
                    "' == 'true' and '",
                    LaunchConfiguration("sanitize_rviz_ld_path"),
                    "' != 'true'",
                ]
            )
        ),
    )

    mtc_node = Node(
        package="dexia_pick_and_place",
        executable="mtc_tutorial",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            planning_pipelines,
            ompl_namespace,
            ompl_yaml,
            robot_description_planning,
            {
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "world_frame": "base_link",
                "arm_group": "arm",
                "gripper_group": "gripper",
                "eef_link": "grasp_frame",
                "arm_home_pose": "home",
                "gripper_open_pose": "open",
                "gripper_close_pose": "close",
                "object_x": LaunchConfiguration("object_x"),
                "object_y": LaunchConfiguration("object_y"),
                "object_z": LaunchConfiguration("object_z"),
                "object_size": LaunchConfiguration("object_size"),
                "object_shape": LaunchConfiguration("object_shape"),
                "object_radius": LaunchConfiguration("object_radius"),
                "object_height": LaunchConfiguration("object_height"),
                "place_x": LaunchConfiguration("place_x"),
                "place_y": LaunchConfiguration("place_y"),
                "place_z": LaunchConfiguration("place_z"),
                "grasp_offset_x": LaunchConfiguration("grasp_offset_x"),
                "grasp_offset_y": LaunchConfiguration("grasp_offset_y"),
                "grasp_offset_z": LaunchConfiguration("grasp_offset_z"),
                "execution_mode": LaunchConfiguration("execution_mode"),
                "direct_pick_yaw": LaunchConfiguration("direct_pick_yaw"),
                "direct_place_yaw": LaunchConfiguration("direct_place_yaw"),
                "cartesian_step_size": LaunchConfiguration("cartesian_step_size"),
                "jump_threshold": LaunchConfiguration("jump_threshold"),
                "approach_min": LaunchConfiguration("approach_min"),
                "approach_max": LaunchConfiguration("approach_max"),
                "lift_min": LaunchConfiguration("lift_min"),
                "lift_max": LaunchConfiguration("lift_max"),
                "retreat_min": LaunchConfiguration("retreat_min"),
                "retreat_max": LaunchConfiguration("retreat_max"),
                "max_solutions": LaunchConfiguration("max_solutions"),
                "enable_gazebo_physical_attach": LaunchConfiguration("enable_gazebo_physical_attach"),
                "gazebo_object_name": LaunchConfiguration("gazebo_object_name"),
                "gazebo_world_name": LaunchConfiguration("world_name"),
                "gazebo_attach_link": LaunchConfiguration("gazebo_attach_link"),
                "gazebo_attach_distance_threshold": LaunchConfiguration("gazebo_attach_distance_threshold"),
                "gazebo_close_threshold": LaunchConfiguration("gazebo_close_threshold"),
                "gazebo_open_threshold": LaunchConfiguration("gazebo_open_threshold"),
                "gazebo_follow_rate_hz": LaunchConfiguration("gazebo_follow_rate_hz"),
            },
        ],
    )

    controllers_to_activate = ["joint_state_broadcaster", "arm_controller"]
    if has_gripper_controller_type:
        controllers_to_activate.append("gripper_controller")

    controller_activator = ExecuteProcess(
        cmd=[
            "python3",
            "-c",
            _controller_activation_script(controllers_to_activate, ros2_controllers_path),
        ],
        output="screen",
    )

    start_controller_activator = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot_node,
            on_exit=[TimerAction(period=2.0, actions=[controller_activator])],
        )
    )
    delayed_mtc = TimerAction(period=1.0, actions=[mtc_node])
    start_mtc_after_controllers = RegisterEventHandler(
        OnProcessExit(target_action=controller_activator, on_exit=[delayed_mtc])
    )

    actions = [
        SetEnvironmentVariable("LD_PRELOAD", ""),
        resource_path,
            gz_sim_server,
            gz_sim_gui,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        move_group,
        start_controller_activator,
        start_mtc_after_controllers,
        rviz_node_sanitized,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + actions)
