# DeXia Robotics Interface

Desktop robotics control studio for a **6-axis** arm: block-based programs, free-motion sliders, optional **ROS 2 / MoveIt 2** integration, **RViz2** visualization, and **Arduino** serial commands (`J1:deg,J2:deg,...`).

## Requirements

- **Python 3.10+**
- **PySide6**, **NumPy**, **pyserial** (see `requirements.txt`)
- **ROS 2 Humble** (Ubuntu 22.04) — optional; the UI runs without ROS using internal simulation of joint motion
- **MoveIt 2** — optional; if `moveit_py` is available it is initialized for advanced planning
- **RViz2** — optional; use **Launch RViz2** in the right panel or start it externally

## Install (Python system-wide, no venv)

This project runs directly on the system interpreter. Do **not** create/activate a virtual environment.

### Windows (Command Prompt or PowerShell)

```bat
cd path\to\ws_moveit\applications\interface-graphique\interface_dexia
py -3 -m pip install --upgrade pip
py -3 -m pip install -r requirements.txt
py -3 dexia_robot_interface\main.py
```

If `py` is unavailable, replace with `python`.

**One-step launcher (Windows):** run `run_dexia.bat`. It installs dependencies into system Python and starts DeXia.

### Linux / macOS

```bash
cd applications/interface-graphique/interface_dexia   # depuis la racine du workspace MoveIt
python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt
python3 dexia_robot_interface/main.py
```

### If `ModuleNotFoundError: PySide6`

Make sure you install with the same interpreter used to launch:

```bash
python3 -m pip install -r requirements.txt
python3 dexia_robot_interface/main.py
```

## Run the application

```bash
python dexia_robot_interface/main.py
```

On Windows you can use `run_dexia.bat` instead (see above).

## Voice agent (Gemini Live) alongside the UI

The DeXia desktop app and the voice stack are **separate processes**. Run the interface in one terminal, then start the voice agent from the **ROS workspace root** (`ws_moveit`) in another:

```bash
cd ~/Desktop/ws_moveit
source install/setup.bash
export DEXIA_GEMINI_KEY_PREFER_FILE=1
python3 src/mtc_tutorial/scripts/voice_agent_node.py --with-robot
```

In parallel (first terminal):

```bash
cd ~/Desktop/ws_moveit
bash features/interface-graphique/run.sh
```

**Important:** `--with-robot` launches RViz, MoveIt, and MTC from the voice script. If you already run MoveIt / RViz / `moveit_bridge` from the DeXia UI or another launch file, **avoid duplicating the stack** — use `python3 src/mtc_tutorial/scripts/voice_agent_node.py` **without** `--with-robot` for voice-only testing, or stop the other stack first.

In **Mode Intelligent**, the dashboard shows a **voice-style pulse** overlay and captions **« Assistant vocal »** (visual only; it does not detect whether the voice process is running).

The UI follows a **Niryo Studio–style layout**: navy top bar, grey background, white panels, left icon rail (Accueil / Programmation / Manuel / …), arm command column with vertical action buttons, right column with 3D / video tabs and telemetry.

Set `DEXIA_RVIZ_CONFIG` to an RViz config file path if you want the in-app **Launch RViz2** button to pass `-d` to `rviz2`.

If RViz does not render inside the panel (common on Wayland sessions), run DeXia in X11 mode:

```bash
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python dexia_robot_interface/main.py
```

## ROS 2 (Ubuntu)

1. Copy `configs/dexia_arm.urdf` and `configs/dexia.launch.py` into a colcon package, or use them as templates.
2. Source ROS and launch:

```bash
source /opt/ros/humble/setup.bash
ros2 launch <your_package> dexia.launch.py
```

3. Ensure joint names in your controllers match `joint_1` … `joint_6` (see `DexiaRobotController.joint_names`) or adjust the code to your URDF.

4. Run DeXia on the same machine (or set `ROS_DOMAIN_ID` consistently).

### Recommended bridge mode (`moveit_bridge`)

For bidirectional sync **MoveIt/RViz ⇄ DeXia sliders** and gripper forwarding, use the `moveit_bridge` ROS2 package in this workspace.

If this app lives at `~/Desktop/ws_moveit/applications/interface-graphique`, the UI resolves URDF and `AMENT_PREFIX_PATH` against the **parent** colcon workspace whenever `~/Desktop/ws_moveit/install/setup.bash` exists. Otherwise it uses the URDF inside this clone’s `src/mon_robot_description`. Force the root with `export DEXIA_WORKSPACE=$HOME/Desktop/ws_moveit`.

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export AMENT_PREFIX_PATH=~/Desktop/ws_moveit/install/moveit_bridge:$AMENT_PREFIX_PATH
ros2 launch moveit_bridge moveit_bridge.launch.py

# Option complète sans RViz externe (pour utiliser RViz intégré DeXia)
ros2 launch moveit_bridge dexia_moveit_stack.launch.py
```

Default topics used by DeXia (real stack, `dexia_real_pickplace.launch.py`):

- Arm FollowJointTrajectory (GUI / MoveIt): `/dexia_arm_controller/follow_joint_trajectory`
- Arm JointTrajectory topic fallback: `/dexia_arm_controller/joint_trajectory`
- Gripper FollowJointTrajectory: `/dexia_gripper_controller/follow_joint_trajectory`
- Serial line stream: `/joint_command` (`std_msgs/String`, lines like `7 90.0`)
- Per-joint commands (optional, radians): `/dexia/command/joint/joint_1` … `/dexia/command/joint/joint_7_left` (see `arduino_bridge_node`)
- Bridge joint command (when `moveit_bridge` is running): `/dexia/command/joints`
- Bridge gripper command: `/dexia/command/gripper`
- Bridge state feedback: `/dexia/state/joints`

Useful env overrides (optional):

```bash
# Real DeXia (defaults in the GUI already match; override for other robots / demos)
export DEXIA_ARM_TRAJECTORY_ACTION=/dexia_arm_controller/follow_joint_trajectory
export DEXIA_ARM_TRAJECTORY_TOPIC=/dexia_arm_controller/joint_trajectory
export DEXIA_GRIPPER_TRAJECTORY_ACTION=/dexia_gripper_controller/follow_joint_trajectory
# Legacy control_msgs/GripperCommand only if needed:
# export DEXIA_GRIPPER_CMD_ACTION=/gripper_controller/gripper_cmd
export DEXIA_BRIDGE_JOINT_CMD_TOPIC=/dexia/command/joints
export DEXIA_BRIDGE_STATE_TOPIC=/dexia/state/joints
export DEXIA_BRIDGE_GRIPPER_CMD_TOPIC=/dexia/command/gripper
# Echo / external tools: publish Float64 per joint from the GUI (off by default)
# export DEXIA_PUBLISH_PER_JOINT_CMD_TOPICS=1
# Prefer /joint_command for sliders (avoids "multiple action servers" if two stacks use the same action name):
# export DEXIA_USE_JOINT_COMMAND_TOPIC_FOR_HW=1   # default on

# Pick and Place Intelligent — live USB preview (close ffplay/other apps using the same /dev/video*)
export DEXIA_INTELLIGENT_CAMERA_DEVICE=/dev/video2
# export DEXIA_INTELLIGENT_CAMERA_INDEX=-1   # auto scan 0..15 if device unset
# export DEXIA_INTELLIGENT_PREFER_V4L2=0      # set 0 to try default backend first (Linux)
# Mode intelligent : afficher les logs ROS + voice_agent dans le terminal qui lance l'UI (defaut).
# export DEXIA_INTELLIGENT_SILENT_LOGS=1     # masquer stdout/stderr des sous-processus (ancien comportement)
# Voix ↔ gemini_vision_node : attente reponse /gemini_vision_answer (secondes)
# export DEXIA_VISION_ANSWER_TIMEOUT_SEC=45
```

### Programme Blockly → bras réel

L’onglet **Programme** (blocs) appelle le **même** moteur que le pilotage : `plan_and_execute_joints` / `plan_and_execute_pose` / `execute_gripper` → `/joint_command` (Arduino) et/ou MoveIt. Aucun autre logiciel n’est requis, mais le **contexte** doit être le bon.

1. **Terminal A** — stack matérielle (depuis le workspace colcon) :

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch moveit_bridge dexia_real_pickplace.launch.py \
  use_fake_hardware:=false \
  serial_port:=/dev/ttyACM0 \
  use_gui:=false \
  run_detector:=false \
  run_pick_place:=false
```

2. **Terminal B** — lancer l’interface **après** avoir sourcé le même workspace (sinon la barre reste en **SIM MODE** et le bras ne reçoit pas les topics) :

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
cd applications/interface-graphique/interface_dexia
python3 dexia_robot_interface/main.py
```

3. Vérifier que le bandeau affiche **ROS READY** (pas **SIM MODE**), puis **Exécuter** sur la page Programme.

Les blocs **Aller à x,y,z** / mouvements cartésiens nécessitent **move_group** (déjà lancé par le `launch` ci-dessus). Ouvrir/fermer pince et positions articulaires passent par la même chaîne que le manuel.

## Arduino serial format

Commands are ASCII lines such as:

```text
J1:90.00,J2:45.00,J3:30.00,J4:60.00,J5:10.00,J6:0.00
```

Joint values are **degrees** (converted from radians inside the app). Gripper lines: `GRIPPER:OPEN` / `GRIPPER:CLOSE`.

## Demo program

Load `programs/demo_program.json` via **Load Program**, then **Run** (with serial or ROS as configured).

## Project layout

- `dexia_robot_interface/main.py` — entry point  
- `dexia_robot_interface/ui/` — PySide6 UI  
- `dexia_robot_interface/robot/` — controller, trajectories, serial, kinematics  
- `configs/` — URDF and example launch file  
- `programs/` — example JSON programs  
