from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.actions import LogInfo
from launch.conditions import IfCondition
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
import os

def generate_launch_description():
    use_ros_camera = LaunchConfiguration('use_ros_camera')
    camera_index = LaunchConfiguration('camera_index')
    show_window = LaunchConfiguration('show_window')
    color_topic = LaunchConfiguration('color_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    enable_pick_place_test = LaunchConfiguration('enable_pick_place_test')
    pick_place_command = LaunchConfiguration('pick_place_command')
    pick_place_trigger_gesture = LaunchConfiguration('pick_place_trigger_gesture')
    pick_place_hold_sec = LaunchConfiguration('pick_place_hold_sec')
    pick_place_cooldown_sec = LaunchConfiguration('pick_place_cooldown_sec')
    enable_hand_follow_in_pick_place_test = LaunchConfiguration('enable_hand_follow_in_pick_place_test')
    stop_on_thumb_down = LaunchConfiguration('stop_on_thumb_down')
    shutdown_on_thumb_down = LaunchConfiguration('shutdown_on_thumb_down')
    auto_start_tracking = LaunchConfiguration('auto_start_tracking')
    resume_on_open_palm = LaunchConfiguration('resume_on_open_palm')

    bridge_common_params = {
        'stop_on_thumb_down': stop_on_thumb_down,
        'shutdown_on_thumb_down': shutdown_on_thumb_down,
        'auto_start_tracking': auto_start_tracking,
        'resume_on_open_palm': resume_on_open_palm,
        'x_limits': [0.30, 0.41],
        'y_limits': [-0.12, 0.12],
        'z_limits': [0.20, 0.32],
        'initial_pose': [0.35, 0.0, 0.25],
        'xy_scale': 0.0008,
        'depth_scale': 0.0010,
        'lpf_alpha': 0.22,
        'max_step_m': 0.008,
        'mapping_mode': 'normalized',
        'delta_x_full_range_px': 170.0,
        'delta_y_full_range_px': 170.0,
        'delta_depth_full_range_mm': 120.0,
        'ratio_deadzone': 0.03,
    }

    follower_common_params = {
        'return_home_on_open': False,
        'goal_throttle_sec': 0.10,
        'min_goal_delta_m': 0.010,
        'failure_cooldown_sec': 0.8,
        'failure_recovery_delta_m': 0.03,
        'ik_timeout_sec': 0.08,
        'target_frame_id': 'world',
        'x_limits': [0.30, 0.39],
        'y_limits': [-0.12, 0.12],
        'z_limits': [0.20, 0.32],
        'arm_joint_names': ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
        'joint_command_topic': '/dexia/command/joints',
        'joint_states_topic': '/joint_states',
        'ik_service': '/compute_ik',
        'gripper_action_name': '/gripper_controller/gripper_cmd',
        'coupled_y_limit_enabled': True,
        'coupled_y_limit_start_z': 0.28,
        'coupled_y_limit_end_z': 0.30,
        'coupled_y_limit_at_end_z': 0.08,
        'coupled_x_max_enabled': True,
        'coupled_x_max_start_z': 0.28,
        'coupled_x_max_end_z': 0.30,
        'coupled_x_max_at_end_z': 0.36,
        'ik_retry_on_fail': True,
        'ik_max_retries': 1,
        'ik_retry_z_max': 0.29,
        'ik_retry_x_max': 0.36,
        'ik_retry_y_scale': 0.85,
    }

    try:
        mtc_pick_place_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('mtc_tutorial'),
                    'launch',
                    'pick_place_demo.launch.py',
                )
            ),
            launch_arguments={
                'command': 'listen',
            }.items(),
            condition=IfCondition(enable_pick_place_test),
        )
    except PackageNotFoundError:
        mtc_pick_place_launch = LogInfo(
            msg='[hand_teleop] mtc_tutorial introuvable: pick&place test ignoré.',
            condition=IfCondition(enable_pick_place_test),
        )

    return LaunchDescription([
        DeclareLaunchArgument('use_ros_camera', default_value='false'),
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('show_window', default_value='true'),
        DeclareLaunchArgument('color_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('enable_pick_place_test', default_value='false'),
        DeclareLaunchArgument('pick_place_command', default_value='all|any|left'),
        DeclareLaunchArgument('pick_place_trigger_gesture', default_value='Closed_Fist'),
        DeclareLaunchArgument('pick_place_hold_sec', default_value='1.0'),
        DeclareLaunchArgument('pick_place_cooldown_sec', default_value='8.0'),
        DeclareLaunchArgument('enable_hand_follow_in_pick_place_test', default_value='false'),
        DeclareLaunchArgument('stop_on_thumb_down', default_value='true'),
        DeclareLaunchArgument('shutdown_on_thumb_down', default_value='true'),
        DeclareLaunchArgument('auto_start_tracking', default_value='false'),
        DeclareLaunchArgument('resume_on_open_palm', default_value='false'),

        # Hand tracker (equivalent handcv)
        Node(
            package='robot_hri',
            executable='hand_teleop_node',
            name='hand_teleop_node',
            parameters=[{
                'use_ros_camera': use_ros_camera,
                'camera_index': camera_index,
                'show_window': show_window,
                'color_topic': color_topic,
                'depth_topic': depth_topic,
            }],
            output='screen'
        ),

        # Bridge gesture + waypoint -> robot commands
        Node(
            package='robot_hri',
            executable='hand_bridge_node',
            name='hand_bridge_node',
            parameters=[bridge_common_params],
            output='screen'
        ),

        # Robot follower (MoveIt)
        Node(
            package='robot_hri',
            executable='hand_follower_node',
            name='hand_follower_node',
            condition=UnlessCondition(enable_pick_place_test),
            parameters=[follower_common_params],
            output='screen'
        ),
        Node(
            package='robot_hri',
            executable='hand_follower_node',
            name='hand_follower_node',
            condition=IfCondition(
                PythonExpression([
                    "'",
                    enable_pick_place_test,
                    "'.lower() == 'true' and '",
                    enable_hand_follow_in_pick_place_test,
                    "'.lower() == 'true'",
                ])
            ),
            parameters=[follower_common_params],
            output='screen'
        ),

        # Optional integration test:
        # Launches scene+MTC in "listen" mode and allows gesture-triggered pick&place.
        mtc_pick_place_launch,
        Node(
            package='robot_hri',
            executable='hand_pick_place_trigger_node',
            name='hand_pick_place_trigger_node',
            parameters=[{
                'trigger_gesture': pick_place_trigger_gesture,
                'hold_seconds': pick_place_hold_sec,
                'cooldown_seconds': pick_place_cooldown_sec,
                'command_on_trigger': pick_place_command,
            }],
            condition=IfCondition(enable_pick_place_test),
            output='screen'
        ),
    ])
