"""Launch the simplified arm+hand direct-joint teleop pipeline.

This launch file starts:
  1. The MoveIt stack (robot model, controllers, RViz)
  2. The hand tracker camera node (hand_teleop_node)
  3. The direct joint mapping node (hand_direct_joint_node)

Unlike the IK-based pipeline, this maps hand X/Y displacement
directly to joint_1/joint_2 angles (−90° → +90°).
Closed fist = gripper close, open palm = gripper open.
"""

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
    add_test_cube = LaunchConfiguration("add_test_cube")

    # Direct joint control parameters
    half_range_px = LaunchConfiguration("half_range_px")
    invert_x = LaunchConfiguration("invert_x")
    invert_y = LaunchConfiguration("invert_y")
    lpf_alpha = LaunchConfiguration("lpf_alpha")
    auto_start = LaunchConfiguration("auto_start")
    use_real_robot = LaunchConfiguration("use_real_robot")
    dry_run = LaunchConfiguration("dry_run")
    serial_port = LaunchConfiguration("serial_port")
    baudrate = LaunchConfiguration("baudrate")

    # ── 1. MoveIt stack (robot + controllers + RViz) ────────────────
    # dexia_moveit_stack ne déclare que hand_teleop_sim ; ne pas lui passer d'autres clés (erreurs / comportements imprévisibles).
    moveit_stack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("moveit_bridge"),
                "launch",
                "dexia_moveit_stack.launch.py",
            )
        ),
        launch_arguments={
            # Pas de sliders: /joint_states vient de dexia_command_joint_states (main → articulations).
            "use_joint_state_gui": "false",
        }.items(),
    )

    # ── 2. Hand tracker (camera + MediaPipe) ────────────────────────
    hand_teleop_node = Node(
        package="robot_hri",
        executable="hand_teleop_node",
        name="hand_teleop_node",
        parameters=[
            {
                "use_ros_camera": use_ros_camera,
                "camera_index": camera_index,
                "show_window": show_window,
                "color_topic": color_topic,
                "depth_topic": depth_topic,
                "depth_proxy_mm_offset": 350.0,
                "depth_proxy_mm_per_unit": 2000.0,
                "waypoint_smooth_alpha": 0.12,
                "waypoint_tilt_smooth_alpha": 0.10,
                "min_tracking_confidence": 0.65,
            }
        ],
        output="screen",
    )

    # ── 3. Direct joint mapper (replaces bridge + follower) ─────────
    direct_joint_node = Node(
        package="robot_hri",
        executable="hand_direct_joint_node",
        name="hand_direct_joint_node",
        parameters=[
            {
                "image_width": 640,
                "image_height": 480,
                "half_range_px": half_range_px,
                "max_joint_angle_rad": 1.5707963,   # π/2 = 90°
                "arm_joint_names": [
                    "joint_1", "joint_2", "joint_3",
                    "joint_4", "joint_5", "joint_6",
                ],
                "neutral_joint_angles": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                "joint_command_topic": "/dexia/command/joints",
                "gripper_command_topic": "/dexia/command/gripper",
                "lpf_alpha": 0.18,
                "adaptive_smoothing": True,
                "adaptive_alpha_min": 0.18,
                "adaptive_alpha_max": 0.30,
                "hold_stable_threshold_rad": 0.02,
                "hold_stable_frames": 5,
                "hold_alpha": 0.02,
                "max_joint_step_rad": 0.0,
                "publish_rate_hz": 25.0,
                "deadzone_ratio": 0.10,
                "tilt_deadzone_ratio": 0.10,
                "joint4_deadzone_ratio": 0.05,
                "joint4_center_radius_px": 15.0,
                "invert_x": invert_x,
                "invert_y": invert_y,
                "auto_start": auto_start,
                "shutdown_on_thumb_down": True,
                "joint1_gain": 1.15,
                "joint2_gain": 1.15,
                "joint4_gain": 1.0,
                "depth_half_range_mm": 50.0,
                "depth_valid_min_mm": 1.0,
                "invert_depth": True,
                "joint3_recede_gain": 1.45,
                "depth_deadzone_ratio": 0.06,
                "diag_deadzone_ratio": 0.04,
                "diag_min_radius_ratio": 0.05,
                "joint5_source": "pitch",
                "joint5_gain": 1.2,
                "pitch_half_range_rad": 0.75,
                "invert_pitch": False,
                "joint6_source": "roll",
                "joint6_gain": 1.2,
                "roll_half_range_rad": 0.85,
            }
        ],
        output="screen",
    )

    # ── 4. Optional test cube ───────────────────────────────────────
    test_cube_node = Node(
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
    )

    # ── 5. Pick & Place scene manager ───────────────────────────────
    enable_pick_place = LaunchConfiguration("enable_pick_place")
    pick_place_node = Node(
        package="robot_hri",
        executable="pick_place_scene_node",
        name="pick_place_scene_node",
        condition=IfCondition(enable_pick_place),
        parameters=[
            {
                "frame_id": "base_link",
                "cube_id": "pick_cube",
                "cube_size": 0.035,
                "cube_start_xyz": [0.32, -0.22, 0.03],
                "cube_rgba": [0.2, 0.6, 1.0, 0.95],
                "place_target_xyz": [0.32, 0.22, 0.03],
                "place_target_rgba": [0.1, 0.9, 0.3, 0.4],
                "attach_link": "grasp_frame",
                "touch_links": ["gripper_left", "gripper_right", "grasp_frame"],
                "attach_distance_m": 0.15,
                "scene_publish_period_sec": 1.5,
                "initial_publish_count": 5,
            }
        ],
        output="screen",
    )

    # ── 6. Arduino bridge (bras réel) ─────────────────────────────────
    # Lit /joint_states (publié par dexia_command_joint_states) → série bras.ino @ 9600.
    calib_yaml = os.path.join(
        get_package_share_directory("moveit_bridge"),
        "config",
        "dexia_calibration.yaml",
    )
    arduino_bridge_node = Node(
        package="moveit_bridge",
        executable="arduino_bridge_node",
        name="arduino_bridge",
        condition=IfCondition(use_real_robot),
        parameters=[
            calib_yaml,
            {
                "serial_port": serial_port,
                "baudrate": baudrate,
                "command_source": "joint_states",
                "dry_run": dry_run,
                # MODE 0 = chaque ligne série met à jour la cible (téléop continu @ 9600).
                "auto_mode": False,
                "read_serial": False,
                "default_speed": 45,
                "deadband_deg": 3.0,
                "max_servo_step_deg": 3.0,
                "send_period_sec": 0.25,
                "forward_serial_pause_sec": 0.012,
                "startup_arm_home_90": False,
                "joint_2_mirror_servo_index": -1,
                "joint_3_mirror_servo_index": 4,
                "joint_3_mirror_invert": False,
                "joint_3_mirror_deg_offset": 0.0,
                "gripper_open_deg": 10.0,
                "gripper_close_deg": 170.0,
            },
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            # Arguments
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument(
                "use_real_robot",
                default_value="true",
                description="Lancer arduino_bridge_node (bras réel via /dev/ttyACM*).",
            ),
            DeclareLaunchArgument(
                "dry_run",
                default_value="false",
                description="Log les commandes série sans ouvrir le port.",
            ),
            DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
            DeclareLaunchArgument(
                "baudrate",
                default_value="9600",
                description="Doit correspondre à Serial.begin() dans hardware/arduino/bras.ino.",
            ),
            DeclareLaunchArgument("spawn_gripper", default_value="true"),
            DeclareLaunchArgument("use_ros_camera", default_value="false"),
            DeclareLaunchArgument("camera_index", default_value="0"),
            DeclareLaunchArgument("show_window", default_value="true"),
            DeclareLaunchArgument("add_test_cube", default_value="false"),
            DeclareLaunchArgument(
                "enable_pick_place",
                default_value="true",
                description="Enable pick & place scene with graspable cube",
            ),
            DeclareLaunchArgument(
                "color_topic", default_value="/camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/camera/aligned_depth_to_color/image_raw",
            ),
            # Direct joint mapping tuning
            DeclareLaunchArgument(
                "half_range_px",
                default_value="180.0",
                description="Pixels from center = full ±90° range",
            ),
            DeclareLaunchArgument(
                "invert_x",
                default_value="false",
                description="Invert left/right mapping",
            ),
            DeclareLaunchArgument(
                "invert_y",
                default_value="true",
                description="Invert up/down mapping (True = hand up → arm up)",
            ),
            DeclareLaunchArgument(
                "lpf_alpha",
                default_value="0.30",
                description="Smoothing factor (0=frozen, 1=instant)",
            ),
            DeclareLaunchArgument(
                "auto_start",
                default_value="true",
                description="Start tracking immediately on launch",
            ),
            # Nodes
            moveit_stack_launch,
            test_cube_node,
            pick_place_node,
            hand_teleop_node,
            direct_joint_node,
            arduino_bridge_node,
        ]
    )
