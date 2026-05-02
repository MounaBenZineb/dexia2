# Tests finaux

## Hand tracking (téléop main + MoveIt / RViz)

```bash
cd ~/Desktop/ws_moveit
source install/setup.bash
bash features/hand-tracking/run.sh
```

Optionnel — index de webcam (ex. `1` à la place de `0`) :

```bash
bash features/hand-tracking/run.sh 1
```

## Pick and place (MTC + MoveIt, démo intégrée)

Une seule fenêtre : lancement complet (MoveIt, RViz, nœud MTC). Après quelques secondes, la tâche part en **mode auto** (`command:=run` par défaut).

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
bash features/pick-and-place/run.sh
```

Si des processus ROS bloquent encore, utilise le script qui nettoie puis lance la même démo :

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
bash scripts/ros/launch_pick_place.sh
```

**Mode manuel (écoute + déclenchement)** — terminal 1 :

```bash
cd ~/Desktop/ws_moveit
source install/setup.bash
ros2 launch mtc_tutorial pick_place_demo.launch.py command:=listen use_planning_scene_tables:=true
```

Terminal 2 — déclencher un pick & place pour **un objet** (donnée = id seul, sans `|`) :

```bash
cd ~/Desktop/ws_moveit
source install/setup.bash
ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'box_blue_1'}"
```

### Tester chaque objet du catalogue

Avec la même démo en **`command:=listen`** (terminal 1 ci-dessus), exécuter une commande par objet :

| Objet (id)           | Commande |
|----------------------|----------|
| Cube bleu            | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'box_blue_1'}"` |
| Cube jaune           | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'box_yellow_2'}"` |
| Cylindre jaune       | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'cylinder_yellow_3'}"` |
| Cercle bleu (plat)   | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'circle_blue_4'}"` |
| Cylindre vert        | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'cylinder_green_5'}"` |
| Triangle rouge      | `ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: 'triangle_red_6'}"` |

Raccourci depuis la racine du workspace :

```bash
source install/setup.bash
bash scripts/ros/commander.sh box_blue_1
bash scripts/ros/commander.sh cylinder_green_5
```

Si le paquet a changé : `colcon build --packages-select mtc_tutorial` puis `source install/setup.bash`.
