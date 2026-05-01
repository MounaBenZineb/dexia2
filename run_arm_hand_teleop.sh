#!/bin/bash

# ╔══════════════════════════════════════════════════════════════╗
# ║  Direct Joint Teleop + Pick & Place                          ║
# ║  Left/Right → joint_1 (-90°/+90°)                           ║
# ║  Up/Down    → joint_2 (-90°/+90°)                           ║
# ║  Closed Fist → gripper close (+ PICK si proche du cube)      ║
# ║  Open Palm   → gripper open  (+ PLACE à la position)        ║
# ╚══════════════════════════════════════════════════════════════╝

CAM_INDEX=${1:-0}

echo "Chargement de l'environnement ROS 2..."
source /opt/ros/humble/setup.bash
source /home/bessma/Desktop/ws_moveit/install/setup.bash

echo "━━━ Lancement du Direct Joint Teleop + Pick&Place ━━━"
echo "  • Fenêtre externe : OUI"
echo "  • RViz            : OUI"
echo "  • Pick & Place    : OUI"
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
    enable_pick_place:=true
