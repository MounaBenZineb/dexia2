import os
import shlex
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from launch.actions import OpaqueFunction
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

# Evite de melanger /joint_states avec un autre robot (ex. InMoov) : move_group
# et ros2_control utilisent uniquement ce topic pour custom_arm.
_CUSTOM_ARM_JOINT_STATES = "/custom_arm_joint_states"
_JOINT_STATE_REMAP = [("/joint_states", _CUSTOM_ARM_JOINT_STATES)]


def _build_rviz_prefix():
    # Keep ROS overlay variables and strip snap/vscode GUI runtime vars that
    # can force loading incompatible snap-shipped glibc/pthread libraries.
    vars_to_unset = {
        "SNAP",
        "SNAP_NAME",
        "SNAP_LIBRARY_PATH",
        "SNAP_INSTANCE_NAME",
        "SNAP_REVISION",
        "SNAP_ARCH",
        "SNAP_DATA",
        "SNAP_COMMON",
        "SNAP_USER_DATA",
        "SNAP_USER_COMMON",
        "SNAP_REAL_HOME",
        "SNAP_CONTEXT",
        "SNAP_COOKIE",
        "SNAP_EUID",
        "SNAP_UID",
        "SNAP_VERSION",
        "SNAP_LAUNCHER_ARCH_TRIPLET",
        "GTK_PATH",
        "GTK_EXE_PREFIX",
        "GTK_IM_MODULE_FILE",
        "GDK_PIXBUF_MODULEDIR",
        "GDK_PIXBUF_MODULE_FILE",
        "GIO_MODULE_DIR",
        "GSETTINGS_SCHEMA_DIR",
        "VSCODE_NLS_CONFIG",
        "XDG_DATA_HOME",
        "XDG_DATA_DIRS",
        "XDG_DATA_DIRS_VSCODE_SNAP_ORIG",
        "LOCPATH",
        "LD_PRELOAD",
        "LD_AUDIT",
        "LD_DEBUG",
    }

    # Also remove any extra env var that points into /snap at runtime.
    protected = {
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "PATH",
        "HOME",
        "USER",
        "LOGNAME",
        "SHELL",
        "DISPLAY",
        "WAYLAND_DISPLAY",
        "XDG_RUNTIME_DIR",
        "DBUS_SESSION_BUS_ADDRESS",
        "XAUTHORITY",
    }
    for key, value in os.environ.items():
        if key in protected:
            continue
        if "/snap/" in value or value.startswith("/snap/"):
            vars_to_unset.add(key)

    clean_xdg_data_home = os.path.join(os.path.expanduser("~"), ".local", "share")
    ld_library_paths = [
        path
        for path in os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if path and "/snap/" not in path and not path.startswith("/snap/")
    ]
    if not ld_library_paths:
        ld_library_paths = [
            "/opt/ros/humble/opt/rviz_ogre_vendor/lib",
            "/opt/ros/humble/lib/x86_64-linux-gnu",
            "/opt/ros/humble/lib",
        ]
    clean_ld_library_path = ":".join(ld_library_paths)
    cmd = ["env"]
    for var_name in sorted(vars_to_unset):
        cmd.extend(["-u", var_name])
    cmd.extend(
        [
            "LD_LIBRARY_PATH=" + clean_ld_library_path,
            "QT_QPA_PLATFORM=xcb",
            "XDG_DATA_HOME=" + clean_xdg_data_home,
            "XDG_DATA_DIRS=/usr/local/share:/usr/share:/var/lib/snapd/desktop",
        ]
    )
    return " ".join(shlex.quote(part) for part in cmd)


def _create_rviz_nodes(context, moveit_config, rviz_base, rviz_prefix):
    """Optionally skip RViz (``use_rviz:=false``) so another process can run RViz embedded (e.g. DeXia)."""
    use = context.launch_configurations.get("use_rviz", "true").lower()
    if use not in ("true", "1"):
        return []
    tutorial = context.launch_configurations.get("rviz_tutorial", "False").lower() in ("true", "1")
    rviz_full_config = os.path.join(rviz_base, "moveit.rviz")
    rviz_empty_config = os.path.join(rviz_base, "moveit_empty.rviz")
    common_params = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.planning_pipelines,
        moveit_config.robot_description_kinematics,
    ]
    if tutorial:
        return [
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                prefix=rviz_prefix,
                arguments=["-d", rviz_empty_config],
                parameters=common_params,
                remappings=_JOINT_STATE_REMAP,
            )
        ]
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="log",
            prefix=rviz_prefix,
            arguments=["-d", rviz_full_config],
            parameters=common_params,
            remappings=_JOINT_STATE_REMAP,
        )
    ]


def generate_launch_description():

    # Command-line arguments
    tutorial_arg = DeclareLaunchArgument(
        "rviz_tutorial", default_value="False", description="Tutorial flag"
    )

    db_arg = DeclareLaunchArgument(
        "db", default_value="False", description="Database flag"
    )

    ros2_control_hardware_type = DeclareLaunchArgument(
        "ros2_control_hardware_type",
        default_value="mock_components",
        description="ROS2 control hardware interface type to use for the launch file -- possible values: [mock_components, isaac]",
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="If false, do not start RViz (e.g. embed rviz2 from another app).",
    )

    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(
            file_path="config/panda.urdf.xacro",
            mappings={
                "ros2_control_hardware_type": LaunchConfiguration(
                    "ros2_control_hardware_type"
                )
            },
        )
        .robot_description_semantic(file_path="config/custom_arm.srdf")
        .trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
        # Un seul pipeline OMPL : les paquets deb chomp/pilz/ompl ne sont pas toujours
        # installés (sinon move_group plante : « Available plugins: » vide).
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Start the actual move_group node/action server
    move_group_capabilities = {"capabilities": "move_group/ExecuteTaskSolutionCapability"}
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), move_group_capabilities],
        arguments=["--ros-args", "--log-level", "info"],
        remappings=_JOINT_STATE_REMAP,
    )

    # RViz (optional: use_rviz:=false for embedded RViz in another process)
    rviz_base = os.path.join(
        get_package_share_directory("moveit_resources_panda_moveit_config"), "launch"
    )
    rviz_prefix = _build_rviz_prefix()
    rviz_opaque = OpaqueFunction(
        function=_create_rviz_nodes,
        kwargs={
            "moveit_config": moveit_config,
            "rviz_base": rviz_base,
            "rviz_prefix": rviz_prefix,
        },
    )

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0.08", "0.0", "0.0", "1.5708", "0.0", "0.0", "world", "base_link"],
    )

    # Publish TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
        remappings=_JOINT_STATE_REMAP,
    )

    # ros2_control using FakeSystem as hardware
    ros2_controllers_path = os.path.join(
        get_package_share_directory("moveit_resources_panda_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ros2_controllers_path],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ]
        + _JOINT_STATE_REMAP,
        output="screen",
    )

    # Un seul spawner en sequence evite les courses (timeouts / double load) entre
    # joint_state_broadcaster, arm_controller et gripper_controller.
    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "arm_controller",
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )
    delayed_controllers_spawner = TimerAction(
        period=3.0,
        actions=[controllers_spawner],
    )

    hand_camera_sim_node = Node(
        package="robot_hri",
        executable="hand_camera_sim",
        name="hand_camera_sim",
        output="screen",
    )

    # Warehouse mongodb server
    db_config = LaunchConfiguration("db")
    mongodb_server_node = Node(
        package="warehouse_ros_mongo",
        executable="mongo_wrapper_ros.py",
        parameters=[
            {"warehouse_port": 33829},
            {"warehouse_host": "localhost"},
            {"warehouse_plugin": "warehouse_ros_mongo::MongoDatabaseConnection"},
        ],
        output="screen",
        condition=IfCondition(db_config),
    )

    return LaunchDescription(
        [
            LogInfo(
                msg="[demo] Joint states du bras sur "
                + _CUSTOM_ARM_JOINT_STATES
                + " (pas /joint_states). Arretez les autres stacks robot "
                "qui publient sur /joint_states ou /tf pour eviter TF_OLD_DATA."
            ),
            tutorial_arg,
            db_arg,
            ros2_control_hardware_type,
            use_rviz_arg,
            rviz_opaque,
            static_tf_node,
            robot_state_publisher,
            move_group_node,
            ros2_control_node,
            delayed_controllers_spawner,
            hand_camera_sim_node,
            mongodb_server_node,
        ]
    )
