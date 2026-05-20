"""Hand tracking seul (camera + controleur). Lancez MoveIt a part (ex. dexia_moveit_stack)."""

import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robot_hri')
    default_yaml = os.path.join(share, 'config', 'dexia_hand_tracking.yaml')
    config_file = LaunchConfiguration('config_file')

    use_ros_camera = LaunchConfiguration('use_ros_camera')
    camera_index = LaunchConfiguration('camera_index')
    show_window = LaunchConfiguration('show_window')
    color_topic = LaunchConfiguration('color_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    enable_pick_place_test = LaunchConfiguration('enable_pick_place_test')

    try:
        mtc_pick_place_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('mtc_tutorial'),
                    'launch',
                    'pick_place_demo.launch.py',
                )
            ),
            launch_arguments={'command': 'listen'}.items(),
            condition=IfCondition(enable_pick_place_test),
        )
    except PackageNotFoundError:
        mtc_pick_place_launch = LogInfo(
            msg='[hand_teleop] mtc_tutorial introuvable: pick&place test ignore.',
            condition=IfCondition(enable_pick_place_test),
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument('use_ros_camera', default_value='false'),
            DeclareLaunchArgument('camera_index', default_value='0'),
            DeclareLaunchArgument('show_window', default_value='true'),
            DeclareLaunchArgument('color_topic', default_value='/camera/color/image_raw'),
            DeclareLaunchArgument(
                'depth_topic',
                default_value='/camera/aligned_depth_to_color/image_raw',
            ),
            DeclareLaunchArgument(
                'config_file',
                default_value=default_yaml,
                description='YAML parametres hand_vision + hand_controller.',
            ),
            DeclareLaunchArgument(
                'enable_pick_place_test',
                default_value='false',
                description='Optionnel : pick_place_demo en mode listen.',
            ),
            LogInfo(
                msg=(
                    '[hand_teleop] Pensez a lancer MoveIt (/compute_ik), ex. '
                    'ros2 launch moveit_bridge dexia_moveit_stack.launch.py'
                )
            ),
            Node(
                package='robot_hri',
                executable='hand_vision_node',
                name='hand_vision_node',
                parameters=[
                    config_file,
                    {
                        'use_ros_camera': use_ros_camera,
                        'camera_index': camera_index,
                        'show_window': show_window,
                        'color_topic': color_topic,
                        'depth_topic': depth_topic,
                    },
                ],
                output='screen',
            ),
            Node(
                package='robot_hri',
                executable='hand_controller_node',
                name='hand_controller_node',
                parameters=[config_file],
                output='screen',
            ),
            mtc_pick_place_launch,
        ]
    )
