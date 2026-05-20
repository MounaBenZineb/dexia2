# moveit_bridge

ROS2 bridge stack between the DeXia UI/MoveIt layer and real hardware driven through Arduino + PCA9685.

## Runtime Architecture (real hardware)

```mermaid
flowchart LR
  ui[DexiaQtInterface]
  moveit[MoveItOrBlocklyTrajectory]
  trajBridge[dexia_trajectory_bridge_node]
  jointTopic["/joint_command (std_msgs/String)"]
  arduinoBridge[arduino_bridge_node]
  firmware[ArduinoFirmware bras.ino]
  pca[PCA9685]
  servos[Servos]

  ui -->|"live joint command"| jointTopic
  moveit -->|"FollowJointTrajectory / JointTrajectory"| trajBridge
  trajBridge -->|"servo_index deg"| jointTopic
  jointTopic --> arduinoBridge
  arduinoBridge -->|"serial"| firmware
  firmware --> pca
  pca --> servos
```

## Nodes and responsibilities

- `moveit_bridge/moveit_bridge_node.py`
  - Converts high-level UI command topics to arm/gripper trajectories.
- `moveit_bridge/dexia_trajectory_bridge_node.py`
  - Exposes `FollowJointTrajectory` action servers.
  - Accepts `JointTrajectory` topics.
  - Converts joint radians to servo degrees and publishes `/joint_command` lines.
  - Mirrors `joint_2` to a secondary servo when configured.
- `moveit_bridge/arduino_bridge_node.py`
  - Subscribes to `/joint_command`.
  - Sends commands over serial to Arduino firmware (`bras.ino` protocol).
  - Optionally listens to joint-state controller feedback.

## Joint naming convention

ROS and mappings use:

- Arm: `joint_1` .. `joint_6`
- Gripper: `joint_7_left`

These names must stay aligned with URDF and MoveIt controller configuration.

## Hardware joint-to-servo mapping (PCA channels 0..7)

Le premier champ série **`bras.ino`** est un index **1…7** (voir `processSerialCommand`: `servoIndex = cmd - 1`), pas un canal PCA brut — **`0` est ignoré**.

`servoChannels[]` dans le firmware : `{0,1,2,3,4,5,7}` → commande **7** = base sur PCA **7**, commande **1** = PCA **0**, etc.

| ROS joint | Commande série (1–7) | PCA (via firmware) | Notes |
|---|---:|---:|---|
| `joint_1` | 7 | 7 | base |
| `joint_2` | 6 | 5 | épaule (+ miroir via config) |
| `joint_3` | 5 | 4 | coude |
| `joint_4` | 4 | 3 | |
| `joint_5` | 3 | 2 | `JOINT_INVERT` |
| `joint_6` | 2 | 1 | `JOINT_INVERT` true |
| `joint_7_left` | 1 | 0 | pince |
| mirror `joint_2` | **3** (PCA 2) | 2 | voir `joint_2_mirror_servo_index` |

Inversion logicielle 3D ↔ réel : `JOINT_INVERT` pour `joint_2`…`joint_5` selon essais.

Mirror parameters are configured in `config/dexia_calibration.yaml`:

- `joint_2_mirror_servo_index` (serial command **3** → PCA channel **2** with `bras.ino`)
- `joint_2_mirror_invert` (`false` by default)
- `joint_2_mirror_deg_offset` (mechanical trim)

## Servo range and safety

- Radian limits for arm joints: `[-90°, +90°]` equivalent, controlled by `DEXIA_ARM_JOINT_HALF_RANGE_DEG=90`.
- Servo command range remains physical `0..180°` with neutral around `90°`.
- Endpoint margin (anti-hard-stop): `DEXIA_SERVO_ENDPOINT_TRIM_DEG`.
- Per-joint calibration offsets are loaded from `dexia_calibration.yaml`.

## Core topics/interfaces

- Input to hardware bridge:
  - `/joint_command` (`std_msgs/String`), payload format: `"<servo_index> <deg>"`.
- Trajectory interfaces:
  - Actions: `/dexia_arm_controller/follow_joint_trajectory`, `/dexia_gripper_controller/follow_joint_trajectory`
  - Topics: `/dexia_arm_controller/joint_trajectory`, `/dexia_gripper_controller/joint_trajectory`

## Run

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Full real stack
ros2 launch moveit_bridge dexia_real_pickplace.launch.py use_fake_hardware:=false
```

## Quick verification flow

1. Check serial connectivity in `arduino_bridge_node` logs.
2. Send one-joint commands with `joint_calibration_node.py`.
3. Verify `joint_2` mirror servo follows channel 1 on channel 2.
4. Run UI sliders and one MoveIt trajectory, ensuring smooth motion and no clipping.

