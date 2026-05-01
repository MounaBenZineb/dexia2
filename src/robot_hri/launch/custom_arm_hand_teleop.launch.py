from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    use_rviz = LaunchConfiguration("use_rviz")
    spawn_gripper = LaunchConfiguration("spawn_gripper")
    camera_index = LaunchConfiguration("camera_index")
    show_window = LaunchConfiguration("show_window")
    use_ros_camera = LaunchConfiguration("use_ros_camera")
    color_topic = LaunchConfiguration("color_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    stop_on_thumb_down = LaunchConfiguration("stop_on_thumb_down")
    shutdown_on_thumb_down = LaunchConfiguration("shutdown_on_thumb_down")
    auto_start_tracking = LaunchConfiguration("auto_start_tracking")
    resume_on_open_palm = LaunchConfiguration("resume_on_open_palm")
    add_test_cube = LaunchConfiguration("add_test_cube")

    moveit_stack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("moveit_bridge"),
                "launch",
                "dexia_moveit_stack.launch.py",
            )
        ),
        launch_arguments={
            "use_rviz": use_rviz,
            "spawn_gripper": spawn_gripper,
            "ros2_control_hardware_type": "mock_components",
        }.items(),
    )

    hand_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("robot_hri"),
                "launch",
                "hand_teleop.launch.py",
            )
        ),
        launch_arguments={
            "use_ros_camera": use_ros_camera,
            "camera_index": camera_index,
            "show_window": show_window,
            "color_topic": color_topic,
            "depth_topic": depth_topic,
            "enable_pick_place_test": "false",
            "stop_on_thumb_down": stop_on_thumb_down,
            "shutdown_on_thumb_down": shutdown_on_thumb_down,
            "auto_start_tracking": auto_start_tracking,
            "resume_on_open_palm": resume_on_open_palm,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("spawn_gripper", default_value="true"),
            DeclareLaunchArgument("use_ros_camera", default_value="false"),
            DeclareLaunchArgument("camera_index", default_value="0"),
            DeclareLaunchArgument("show_window", default_value="true"),
            DeclareLaunchArgument("stop_on_thumb_down", default_value="true"),
            DeclareLaunchArgument("shutdown_on_thumb_down", default_value="true"),
            DeclareLaunchArgument("auto_start_tracking", default_value="false"),
            DeclareLaunchArgument("resume_on_open_palm", default_value="false"),
            DeclareLaunchArgument("add_test_cube", default_value="true"),
            DeclareLaunchArgument("color_topic", default_value="/camera/color/image_raw"),
            DeclareLaunchArgument(
                "depth_topic", default_value="/camera/aligned_depth_to_color/image_raw"
            ),
            moveit_stack_launch,
            Node(
                package="robot_hri",
                executable="test_cube_scene_node",
                name="test_cube_scene_node",
                condition=IfCondition(add_test_cube),
                parameters=[
                    {
                        "frame_id": "base_link",
                        "cube_id": "teleop_test_cube",
                        "cube_size_xyz": [0.05, 0.05, 0.05],
                        "cube_pose_xyz": [0.26, 0.0, 0.055],
                        "cube_rgba": [0.95, 0.35, 0.1, 0.95],
                    }
                ],
                output="screen",
            ),
            hand_teleop_launch,
        ]
    )
