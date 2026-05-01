#!/bin/bash

# Script pour lancer le teleop avec fenetre externe et RViz
# Usage: ./run_teleop_external.sh [camera_index]

CAM_INDEX=${1:-0}

echo "Chargement de l'environnement..."
source /opt/ros/humble/setup.bash
source /home/bessma/Desktop/ws_moveit/install/setup.bash

echo "Lancement de la téléopération (Caméra index: $CAM_INDEX)..."
echo "La fenêtre externe OpenCV va s'ouvrir, et le flux est aussi dans RViz."

ros2 launch robot_hri custom_arm_hand_teleop.launch.py \
    use_rviz:=true \
    show_window:=true \
    use_ros_camera:=false \
    camera_index:=$CAM_INDEX
