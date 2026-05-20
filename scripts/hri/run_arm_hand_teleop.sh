#!/bin/bash

# ╔══════════════════════════════════════════════════════════════╗
# ║  Direct Joint Teleop + Pick & Place                          ║
# ║  Left/Right → joint_1 (-90°/+90°)                           ║
# ║  Up/Down    → joint_2 (-90°/+90°)                           ║
# ║  Closed Fist → gripper close (+ PICK si proche du cube)      ║
# ║  Open Palm   → gripper open  (+ PLACE à la position)        ║
# ╚══════════════════════════════════════════════════════════════╝

CAM_INDEX=${1:-0}
SERIAL_PORT=${2:-/dev/ttyACM0}

echo "Chargement de l'environnement ROS 2..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WORKSPACE="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace introuvable (cherchez src/robot_hri depuis ce script)."
  exit 1
}
if [[ ! -f "$WORKSPACE/install/setup.bash" ]] && [[ ! -f "$WORKSPACE/install/local_setup.bash" ]]; then
  echo "Erreur: pas de install/setup.bash dans : $WORKSPACE"
  echo "  → Compilez le paquet : cd \"$WORKSPACE\" && source /opt/ros/humble/setup.bash && colcon build --packages-select robot_hri --symlink-install && source install/setup.bash"
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

echo "━━━ Lancement du Direct Joint Teleop + Pick&Place ━━━"
echo "  • Fenêtre caméra OpenCV : OUI (voir show_window dans le launch)"
echo "  • RViz            : OUI"
echo "  • Pick & Place    : OUI"
echo "  • Bras réel       : OUI (port $SERIAL_PORT @ 9600 baud)"
echo ""
echo "  Contrôles :"
echo "    Main gauche/droite  → joint_1 (rotation base)"
echo "    Main haut/bas       → joint_2 (épaule)"
echo "    🤜 Poing fermé      → fermer gripper / PICK"
echo "    🖐️  Main ouverte     → ouvrir gripper / PLACE"
echo "    👍 Pouce en haut    → pause"
echo "    👎 Pouce en bas     → arrêt"
echo ""
echo "  Scene :"
echo "    🔵 Cube bleu       → objet à saisir"
echo "    🟢 Cube vert ghost → position de placement cible"
echo ""

ros2 launch robot_hri arm_hand_teleop.launch.py \
    use_rviz:=true \
    show_window:=true \
    use_ros_camera:=false \
    camera_index:=$CAM_INDEX \
    enable_pick_place:=true \
    use_real_robot:=true \
    serial_port:=$SERIAL_PORT \
    baudrate:=9600
