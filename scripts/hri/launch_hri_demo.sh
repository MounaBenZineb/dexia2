#!/bin/bash

# Nettoyage de securite pour VirtualBox
echo "Nettoyage des anciens processus..."
pkill -9 -f "mtc_node"
pkill -9 -f "gemini_node" 
pkill -9 -f "rviz2"
pkill -9 -f "move_group"
sleep 2

echo "Démarrage du système ROS 2 OPTIMISÉ..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WORKSPACE="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace colcon introuvable."
  exit 1
}
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

# Lancement HRI (sans micro pour economiser la RAM)
ros2 launch robot_hri robot_hri.launch.py &
HRI_PID=$!
sleep 5

# Lancement Robot
ros2 launch moveit_resources_panda_moveit_config demo.launch.py &
ROBOT_PID=$!

echo "Attente de MoveIt (20s)..."
sleep 20

# Noeuds finaux
ros2 launch mtc_tutorial pick_place_demo.launch.py \
  eef_link:=grasp_frame \
  attach_link:=grasp_frame \
  use_planning_scene_tables:=true \
  object_z:=0.1275 \
  place_z:=0.1275 &
sleep 5
ros2 run robot_hri scene_node &

echo "SYSTEME PRET. Donnez vos ordres !"
wait $HRI_PID $ROBOT_PID
