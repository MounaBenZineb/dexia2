#!/bin/bash

# Script pour lancer le teleop avec fenetre externe et RViz
# Usage: bash scripts/hri/run_teleop_external.sh [camera_index]

CAM_INDEX=${1:-0}

echo "Chargement de l'environnement..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WORKSPACE="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace colcon introuvable."
  exit 1
}
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

echo "Lancement de la téléopération (Caméra index: $CAM_INDEX)..."
echo "La fenêtre externe OpenCV va s'ouvrir, et le flux est aussi dans RViz."

ros2 launch robot_hri custom_arm_hand_teleop.launch.py \
    use_rviz:=true \
    show_window:=true \
    use_ros_camera:=false \
    camera_index:=$CAM_INDEX
