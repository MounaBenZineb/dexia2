#!/bin/bash
# ═══════════════════════════════════════════════════════════════════════════════
#  LANCEUR MANUEL — 3 Terminaux pour DeXia Interface
# ═══════════════════════════════════════════════════════════════════════════════

WORKSPACE="/home/bessma/Desktop/ws_moveit"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_DOMAIN_ID

echo ""
echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║         DEXIA INTERFACE — MODE MANUEL (3 Terminaux)                  ║"
echo "╚══════════════════════════════════════════════════════════════════════╝"
echo ""
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo ""
echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║ TERMINAL 1 — Lancer d'abord :                                        ║"
echo "╠══════════════════════════════════════════════════════════════════════╣"
echo "source /opt/ros/humble/setup.bash"
echo "source $WORKSPACE/install/setup.bash"
echo "ros2 launch moveit_bridge dexia_moveit_stack.launch.py use_fake_hardware:=true"
echo ""
echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║ TERMINAL 2 — (optionnel, pour pick & place) :                        ║"
echo "╠══════════════════════════════════════════════════════════════════════╣"
echo "source /opt/ros/humble/setup.bash"
echo "source $WORKSPACE/install/setup.bash"
echo "ros2 launch mtc_tutorial pick_place_demo.launch.py"
echo ""
echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║ TERMINAL 3 — Lancer l'interface (après que MoveIt soit prêt) :         ║"
echo "╠══════════════════════════════════════════════════════════════════════╣"
echo "cd $WORKSPACE/dexia_interface/interface_dexia"
echo "DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py"
echo ""
