# Pick and place (overlay)

Clone du dépôt [pick-and-place](https://github.com/bessmabennjimia105-ops/pick-and-place) : packages `dexia_pick_and_place`, `mtc_tutorial`, `mon_robot_description`, `moveit_resources_panda_moveit_config` (dossier `panda_moveit_config/`). Le dossier `PICK_AND_PLACE-main/` est ignoré par colcon (`COLCON_IGNORE`).

## Build (overlay du workspace principal)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
cd pick_and_place
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --allow-overriding moveit_resources_panda_moveit_config mon_robot_description mtc_tutorial dexia_pick_and_place
source install/setup.bash
```

## Lancement sans Gazebo (fake hardware + MoveIt)

Ne pas utiliser `pick_place_demo.launch.py` : il est prévu pour **Gazebo** (`ros_gz_sim`).

Depuis une fois le build fait, dans **un** terminal :

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash          # workspace principal (moveit_bridge, etc.)
source pick_and_place/install/setup.bash
ros2 launch dexia_pick_and_place mtc_demo.launch.py
```

Sans interface RViz (plus léger) :

```bash
ros2 launch dexia_pick_and_place mtc_demo.launch.py use_rviz:=false
```

## Gemini Robotics-ER 1.6 (camera USB + commande langage naturel)

Le script `gemini_vision_node.py` est installé sous le paquet **`dexia_pick_and_place`** (source dans `mtc_tutorial/src/`) pour éviter les collisions avec un `mtc_tutorial` déjà présent dans un autre overlay.

### Dépendances Python (hors rosdep)

```bash
python3 -m pip install -U google-genai opencv-python pillow
```

### Clé API

```bash
export GEMINI_API_KEY="votre_cle"
# ou
export GOOGLE_API_KEY="votre_cle"
```

Vous pouvez aussi placer la clé dans un fichier `.gemini_api_key` à la racine du workspace (`DEXIA_WORKSPACE` ou `~/Desktop/ws_moveit/.gemini_api_key`, une ligne).

### Lancement (sans Gazebo)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
source pick_and_place/install/setup.bash
ros2 launch dexia_pick_and_place gemini_pick_place.launch.py use_rviz:=false
```

Arguments utiles : `camera_index` (`-1` = auto sur les indices 0..15), `camera_device:=/dev/video0` (prioritaire sur l’index), `prefer_v4l2` (défaut Linux : V4L2), `camera_warmup_reads` / `camera_warmup_delay_sec` si la première image est vide. Vérifier `ls /dev/video*` et le groupe système `video` (`sudo usermod -aG video $USER` puis reconnexion).

### Envoyer une commande

Dans un **autre** terminal (même sourcing) :

```bash
ros2 topic pub --once /nl_command std_msgs/msg/String '{data: "prends le cylindre vert"}'
```

IDs catalogue reconnus (alignés sur `pick_place_node`) : `cube_red_1`, `cylinder_green_2`, `sphere_blue_3`, `box_yellow_4`, `cone_magenta_5`.

**Sécurité** : valider en simulation / vitesses basses avant tout essai sur bras réel ; le modèle peut se tromper.

## Lancement avec Gazebo (nécessite `ros_gz_sim`)

```bash
sudo apt install ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-ros-gz-interfaces
ros2 launch dexia_pick_and_place pick_place_demo.launch.py
```

L’ancien dossier a été renommé en `pick_and_place_old/` à la racine du workspace.
