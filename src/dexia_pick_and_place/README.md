# dexia_pick_and_place

Package ROS 2 pour le pick-and-place Dexia (bras reel + vision + MoveIt).

## Liens avec le workspace

| Composant | Package | Role |
|-----------|---------|------|
| Bras reel, MoveIt, Arduino | `moveit_bridge` | `dexia_real_pickplace.launch.py` |
| Vision eye-in-hand (bbox %) | `pick_and_place` | `vision_node` → `/detected_objects` |
| Orchestrateur pick ROS | `moveit_bridge` | `pick_place_orchestrator` → `/pick_place/command` |
| Vision Gemini ER + catalogue MTC | `dexia_pick_and_place` | `gemini_vision_node.py` |
| Pick MTC (C++) | `mtc_tutorial` | `pick_place_node` |
| Pont de topics | `dexia_pick_and_place` | `pick_place_topic_bridge.py` |

## Lancement recommande (orchestrateur + vision USB)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export GEMINI_API_KEY=...   # optionnel si quota OK

ros2 launch dexia_pick_and_place dexia_pick_place.launch.py \
  serial_port:=/dev/ttyACM0 \
  pipeline:=orchestrator
```

Commandes pick :

```bash
ros2 topic pub -1 /pick_place/command std_msgs/msg/String "{data: marqueur}"
ros2 topic pub -1 /pick_place/command std_msgs/msg/String "{data: test}"
ros2 topic pub -1 /pick_place/command std_msgs/msg/String "{data: home}"
```

## Pipeline MTC (ancien flux catalogue)

```bash
ros2 launch dexia_pick_and_place dexia_pick_place.launch.py pipeline:=mtc serial_port:=/dev/ttyACM0
ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: cube_red_1}"
```

## Pont de topics (orchestrateur)

Quand `pipeline:=orchestrator`, le noeud `pick_place_topic_bridge` relie :

- `/trigger_pick_place` → `/pick_place/command`
- `/nl_command` → `/pick_place/command`
- `/gemini_vision_answer` → `/detected_objects` (format orchestrateur)

## Build

```bash
colcon build --packages-select dexia_pick_and_place moveit_bridge pick_and_place --symlink-install
```
