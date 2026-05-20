import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.event_handlers import OnProcessExit
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def _flatten_moveit_node_params(moveit_dict):
    """Merge /**/ros__parameters into the top level for Node(parameters=[...]).

    moveit_config.to_dict() keeps controller / trajectory keys under the literal
    key '/**', which param files expand but programmatic dicts do not; move_group
    then sees no controller_names.
    """
    out = {k: v for k, v in moveit_dict.items() if k != "/**"}
    scoped = moveit_dict.get("/**", {}).get("ros__parameters")
    if scoped:
        out.update(scoped)
    return out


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


def generate_launch_description():
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Start RViz with MTC visualization.",
    )
    enable_delayed_pick_arg = DeclareLaunchArgument(
        "enable_delayed_pick",
        default_value="true",
        description="If true, start dexia_pick_and_place/mtc_tutorial after arm spawner (auto demo). "
        "If false, skip (e.g. use pick_place_node + Gemini on /trigger_pick_place).",
    )
    object_x_arg = DeclareLaunchArgument("object_x", default_value="0.30")
    object_y_arg = DeclareLaunchArgument("object_y", default_value="0.12")
    object_z_arg = DeclareLaunchArgument("object_z", default_value="0.0525")
    object_size_arg = DeclareLaunchArgument("object_size", default_value="0.04")
    place_x_arg = DeclareLaunchArgument("place_x", default_value="0.30")
    place_y_arg = DeclareLaunchArgument("place_y", default_value="-0.15")
    place_z_arg = DeclareLaunchArgument("place_z", default_value="0.0525")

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

    move_group_capabilities = {"capabilities": "move_group/ExecuteTaskSolutionCapability"}

    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            _flatten_moveit_node_params(moveit_config.to_dict()),
            move_group_capabilities,
        ],
    )

    rviz_config_file = get_package_share_directory("dexia_pick_and_place") + "/launch/mtc.rviz"
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        additional_env=_rviz_sanitized_env(),
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "world", "base_link"],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    ros2_controllers_path = os.path.join(
        get_package_share_directory("moveit_resources_panda_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
        output="both",
    )

    joint_state_spawner = ExecuteProcess(
        cmd=["ros2 run controller_manager spawner joint_state_broadcaster -c /controller_manager"],
        shell=True,
        output="screen",
    )
    arm_spawner = ExecuteProcess(
        cmd=["ros2 run controller_manager spawner arm_controller -c /controller_manager"],
        shell=True,
        output="screen",
    )

    pick_place_demo = Node(
        package="dexia_pick_and_place",
        executable="mtc_tutorial",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "object_x": LaunchConfiguration("object_x"),
                "object_y": LaunchConfiguration("object_y"),
                "object_z": LaunchConfiguration("object_z"),
                "object_size": LaunchConfiguration("object_size"),
                "place_x": LaunchConfiguration("place_x"),
                "place_y": LaunchConfiguration("place_y"),
                "place_z": LaunchConfiguration("place_z"),
                "tcp_tool_frame": "",
                "tcp_tool_frame_required": False,
                "tcp_warn_if_joint_not_fixed": True,
            },
        ],
    )

    delayed_pick_place = TimerAction(period=5.0, actions=[pick_place_demo])
    start_arm_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=joint_state_spawner, on_exit=[arm_spawner])
    )
    start_mtc_after_arm = RegisterEventHandler(
        OnProcessExit(target_action=arm_spawner, on_exit=[delayed_pick_place]),
        condition=IfCondition(LaunchConfiguration("enable_delayed_pick")),
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            enable_delayed_pick_arg,
            object_x_arg,
            object_y_arg,
            object_z_arg,
            object_size_arg,
            place_x_arg,
            place_y_arg,
            place_z_arg,
            rviz_node,
            static_tf,
            robot_state_publisher,
            run_move_group_node,
            ros2_control_node,
            joint_state_spawner,
            start_arm_after_jsb,
            start_mtc_after_arm,
        ]
    )
