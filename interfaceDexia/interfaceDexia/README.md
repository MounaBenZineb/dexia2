# DeXia Robotics Interface

Desktop robotics control studio for a **6-axis** arm: block-based programs, free-motion sliders, optional **ROS 2 / MoveIt 2** integration, **RViz2** visualization, and **Arduino** serial commands (`J1:deg,J2:deg,...`).

## Requirements

- **Python 3.10+**
- **PySide6**, **NumPy**, **pyserial** (see `requirements.txt`)
- **ROS 2 Humble** (Ubuntu 22.04) — optional; the UI runs without ROS using internal simulation of joint motion
- **MoveIt 2** — optional; if `moveit_py` is available it is initialized for advanced planning
- **RViz2** — optional; use **Launch RViz2** in the right panel or start it externally

## Install (Python)

### Windows (Command Prompt or PowerShell)

Always install **into the same interpreter** that runs the app (use `python -m pip`, not bare `pip`):

```bat
cd path\to\interfaceDexia
py -3 -m venv .venv
```

**PowerShell** — activate the venv (note the leading `.\`; without it, activation often fails):

```powershell
.\.venv\Scripts\Activate.ps1
```

If scripts are blocked, run once: `Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser`

Then:

```powershell
python -m pip install -r requirements.txt
python dexia_robot_interface\main.py
```

**One-step launcher (recommended on Windows):** double-click or run `run_dexia.bat` from the project folder. It creates `.venv` if needed and runs `python -m pip install` with the venv’s `python.exe`, so PySide6 is installed in the right place.

### Linux / macOS

```bash
cd interfaceDexia
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python dexia_robot_interface/main.py
```

### If `ModuleNotFoundError: PySide6` with `(.venv)` active

Your `pip` was probably installing to **global** Python while `python` came from the **venv**. Fix:

```text
deactivate
python -m pip install -r requirements.txt
```

(Use the same `python` you use to start the app.) Or delete the broken `.venv` folder, close any program locking it (including terminals), then recreate the venv and run `run_dexia.bat` or `python -m pip install ...` again.

### If venv creation fails with `Permission denied` on `.venv\Scripts\python.exe`

Another process may be locking the file (antivirus, IDE, old terminal). Close those, delete the `.venv` folder, and run `py -3 -m venv .venv` again. If it persists, create the venv elsewhere, e.g. `python -m venv %USERPROFILE%\.venvs\dexia` and run that `python.exe` with the project on `PYTHONPATH`, or run without a venv using your global Python where PySide6 is already installed: `python -m pip install -r requirements.txt` then `python dexia_robot_interface\main.py`.

## Run the application

```bash
python dexia_robot_interface/main.py
```

On Windows you can use `run_dexia.bat` instead (see above).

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

```bash
cd /home/bessma/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export AMENT_PREFIX_PATH=/home/bessma/Desktop/ws_moveit/install/moveit_bridge:$AMENT_PREFIX_PATH
ros2 launch moveit_bridge moveit_bridge.launch.py

# Option complète sans RViz externe (pour utiliser RViz intégré DeXia)
ros2 launch moveit_bridge dexia_moveit_stack.launch.py
```

Default topics used by DeXia:

- Arm trajectory output: `/arm_controller/joint_trajectory`
- Bridge joint command: `/dexia/command/joints`
- Bridge gripper command: `/dexia/command/gripper`
- Bridge state feedback: `/dexia/state/joints`

Useful env overrides (optional):

```bash
export DEXIA_ARM_TRAJECTORY_TOPIC=/arm_controller/joint_trajectory
export DEXIA_BRIDGE_JOINT_CMD_TOPIC=/dexia/command/joints
export DEXIA_BRIDGE_STATE_TOPIC=/dexia/state/joints
export DEXIA_BRIDGE_GRIPPER_CMD_TOPIC=/dexia/command/gripper
```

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
