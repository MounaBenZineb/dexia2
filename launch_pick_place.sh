#!/bin/bash
# ============================================================
#  Script : Lance le nœud Pick & Place MTC (Terminal 2)
#  Usage  : bash launch_pick_place.sh
#  ⚠️  Assurez-vous que launch_demo.sh tourne DÉJÀ (Terminal 1)
# ============================================================
echo "=========================================="
echo "  🦾 Lancement Pick & Place MTC (Terminal 2)"
echo "=========================================="

source /opt/ros/humble/setup.bash
source /home/bessma/Desktop/ws_moveit/install/setup.bash

echo "✅ ROS 2 Humble sourcé"
echo "🚀 Lancement du nœud MTC pick_place_demo..."
echo ""
echo "  📋 Stages qui vont s'exécuter :"
echo "     1. Open Hand"
echo "     2. Move to Pick"
echo "     3. Approach Object"
echo "     4. Generate Grasp Pose + IK"
echo "     5. Allow Collision (hand, object)"
echo "     6. Close Hand"
echo "     7. Attach Object"
echo "     8. Lift Object"
echo "     9. Move to Place"
echo "    10. Generate Place Pose + IK"
echo "    11. Open Hand (release)"
echo "    12. Forbid Collision (hand, object)"
echo "    13. Detach Object"
echo "    14. Retreat"
echo "    15. Return Home"
echo ""
echo "  👁️  Regardez le panneau 'Motion Planning Tasks' dans RViz"
echo ""

ros2 launch mtc_tutorial pick_place_demo.launch.py
