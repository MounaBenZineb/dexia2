#!/bin/bash
# ============================================================
#  Script : Lance l'environnement MoveIt + RViz (Terminal 1)
#  Usage  : bash launch_demo.sh
# ============================================================
echo "=========================================="
echo "  🤖 Lancement MoveIt + RViz (Terminal 1)"
echo "=========================================="

source /opt/ros/humble/setup.bash
source ~/ws_moveit/install/setup.bash

echo "✅ ROS 2 Humble sourcé"
echo "🚀 Lancement demo.launch.py ..."
echo ""
echo "  ⚡ RViz2 va s'ouvrir avec le bras Panda"
echo "  ⚡ move_group, ros2_control et controllers démarrent"
echo ""
echo "  ➡️  Une fois prêt, lancez dans un SECOND terminal :"
echo "     bash ~/ws_moveit/launch_pick_place.sh"
echo ""

ros2 launch moveit_resources_panda_moveit_config demo.launch.py
