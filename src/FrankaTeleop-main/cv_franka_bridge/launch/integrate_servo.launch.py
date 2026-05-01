import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    TextSubstitution,
)
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def _package_exists(package_name):
    try:
        get_package_share_directory(package_name)
        return True
    except PackageNotFoundError:
        return False


def generate_launch_description():
    realsense_available = _package_exists("realsense2_camera")
    gripper_available = _package_exists("franka_gripper")
    handcv_available = _package_exists("handcv")
    can_run_camera_pipeline = handcv_available

    camera_pipeline_condition = TextSubstitution(text="true")
    camera_launch_use_realsense = LaunchConfiguration("use_realsense")

    if not can_run_camera_pipeline:
        camera_pipeline_condition = TextSubstitution(text="false")
    elif not realsense_available:
        # Force webcam/usb path inside handcv camera launch when RealSense is missing.
        camera_launch_use_realsense = TextSubstitution(text="false")

    launch_actions = [
        DeclareLaunchArgument(
            name="use_fake_hardware",
            default_value="true",
            description="whether or not to use fake hardware.",
        ),
        DeclareLaunchArgument(
            name="use_rviz",
            default_value="true",
            description="whether or not to use rviz.",
        ),
        DeclareLaunchArgument(
            name="robot_ip",
            default_value="dont-care",
            description="IP address of the robot",
        ),
        DeclareLaunchArgument(
            name="use_realsense",
            default_value="true",
            description="whether or not to use realsense camera.",
        ),
        DeclareLaunchArgument(
            name="webcam_index",
            default_value="0",
            description="PC webcam index used when use_realsense:=false.",
        ),
        DeclareLaunchArgument(
            name="run_franka_teleop",
            default_value="true",
            description="whether or not to run franka teleop.",
        ),
        DeclareLaunchArgument(
            name="rviz_file",
            default_value="integrate_servo.rviz",
            description="rviz file to use.",
        ),
        DeclareLaunchArgument(
            name="x_limits",
            default_value="0.2,0.6",
            description="x limits for the bounding box of the end effector. Format: min,max",
        ),
        DeclareLaunchArgument(
            name="y_limits",
            default_value="-0.25,0.25",
            description="y limits for the bounding box of the end effector. Format: min,max",
        ),
        DeclareLaunchArgument(
            name="z_limits",
            default_value="0.1,0.6",
            description="z limits for the bounding box of the end effector. Format: min,max",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [FindPackageShare("franka_teleop"), "launch", "franka_rviz.launch.py"]
                    )
                ]
            ),
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            launch_arguments={
                "robot_ip": LaunchConfiguration("robot_ip"),
                "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                "use_rviz": "true",
                "rviz_file": PathJoinSubstitution(
                    [FindPackageShare("cv_franka_bridge"), "config", LaunchConfiguration("rviz_file")]
                ),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [FindPackageShare("franka_teleop"), "launch", "franka_servo.launch.py"]
                    )
                ]
            ),
            condition=IfCondition(LaunchConfiguration("run_franka_teleop")),
            launch_arguments={
                "robot_ip": LaunchConfiguration("robot_ip"),
                "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                "use_rviz": "false",
            }.items(),
        ),
        Node(
            package="cv_franka_bridge",
            executable="cv_franka_bridge",
            output="screen",
            condition=IfCondition(camera_pipeline_condition),
            parameters=[
                {"x_limits": LaunchConfiguration("x_limits")},
                {"y_limits": LaunchConfiguration("y_limits")},
                {"z_limits": LaunchConfiguration("z_limits")},
            ],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=[
                "--x",
                "0",
                "--y",
                "0",
                "--z",
                "0",
                "--yaw",
                "-1.5708",
                "--pitch",
                "0",
                "--roll",
                "-1.5708",
                "--frame-id",
                "panda_link0",
                "--child-frame-id",
                "camera_link",
            ],
        ),
    ]

    if can_run_camera_pipeline:
        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        os.path.join(
                            get_package_share_directory("handcv"),
                            "launch",
                            "camera.launch.py",
                        )
                    ]
                ),
                launch_arguments={
                    "use_realsense": camera_launch_use_realsense,
                    "webcam_index": LaunchConfiguration("webcam_index"),
                }.items(),
                condition=IfCondition(camera_pipeline_condition),
            )
        )
    elif not handcv_available:
        launch_actions.append(
            LogInfo(msg="[integrate_servo] package 'handcv' not found, camera pipeline disabled.")
        )
    else:
        launch_actions.append(
            LogInfo(
                msg=(
                    "[integrate_servo] no camera backend found "
                    "(missing 'realsense2_camera' and 'usb_cam'), camera pipeline disabled."
                )
            )
        )

    if not realsense_available:
        launch_actions.append(
            LogInfo(
                msg=(
                    "[integrate_servo] package 'realsense2_camera' not found, "
                    "switching to PC webcam/usb fallback."
                )
            )
        )

    if gripper_available:
        launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        os.path.join(
                            get_package_share_directory("franka_gripper"),
                            "launch",
                            "gripper.launch.py",
                        )
                    ]
                ),
                condition=IfCondition(LaunchConfiguration("run_franka_teleop")),
                launch_arguments={
                    "robot_ip": LaunchConfiguration("robot_ip"),
                    "use_fake_hardware": LaunchConfiguration("use_fake_hardware"),
                }.items(),
            )
        )
    else:
        launch_actions.append(
            LogInfo(
                msg=(
                    "[integrate_servo] package 'franka_gripper' not found, "
                    "gripper launch skipped."
                )
            )
        )

    return LaunchDescription(launch_actions)
