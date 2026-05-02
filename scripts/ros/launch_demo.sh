#!/bin/bash
# ============================================================
#  Script : Lance l'environnement MoveIt + RViz (Terminal 1)
#  Usage  : bash scripts/ros/launch_demo.sh  (depuis la racine du workspace)
# ============================================================
echo "=========================================="
echo "  🤖 Lancement MoveIt + RViz (Terminal 1)"
echo "=========================================="

# === NETTOYAGE : tuer les processus zombies de la session précédente ===
echo "🧹 Nettoyage des anciens processus ROS..."
pkill -9 -f "ros2_control_node" 2>/dev/null || true
pkill -9 -f "move_group" 2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "controller_manager" 2>/dev/null || true
sleep 2
echo "✅ Nettoyage terminé"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WORKSPACE="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace colcon introuvable (install/setup.bash)."
  exit 1
}
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

export LIBGL_ALWAYS_SOFTWARE=1

echo "✅ ROS 2 Humble sourcé"
echo "🚀 Lancement demo.launch.py ..."
echo ""
echo "  ⚡ RViz2 va s'ouvrir avec le bras Panda"
echo "  ⚡ move_group, ros2_control et controllers démarrent"
echo ""
echo "  ➡️  Une fois prêt, lancez dans un SECOND terminal :"
echo "     bash scripts/ros/launch_pick_place.sh"
echo ""

ros2 launch moveit_resources_panda_moveit_config demo.launch.py
