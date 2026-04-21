# moveit_bridge

ROS2 bridge between DeXia interface commands and MoveIt/ros2_control controllers.

## Run

```bash
source /opt/ros/humble/setup.bash
source /home/bessma/Desktop/ws_moveit/install/setup.bash
export AMENT_PREFIX_PATH=/home/bessma/Desktop/ws_moveit/install/moveit_bridge:$AMENT_PREFIX_PATH

# Bridge only (MoveIt stack already running)
ros2 launch moveit_bridge moveit_bridge.launch.py

# Full stack (MoveIt + controllers + bridge, without external RViz)
ros2 launch moveit_bridge dexia_moveit_stack.launch.py
```

## Topics

- Subscribes `/dexia/command/joints` (`sensor_msgs/JointState`)
- Subscribes `/dexia/command/gripper` (`std_msgs/String`)
- Publishes `/arm_controller/joint_trajectory` (`trajectory_msgs/JointTrajectory`)
- Publishes `/dexia/state/joints` (`sensor_msgs/JointState`)
- Subscribes `/joint_states` and forwards filtered state

## Parameters

- `arm_joint_names` (default: `joint_1..joint_6`)
- `gripper_joint_name` (default: `joint_7_left`)
- `command_duration_sec` (default: `0.25`)
- `min_command_period_sec` (default: `0.06`)
- `gripper_open_position` (default: `0.02`)
- `gripper_close_position` (default: `0.0`)
