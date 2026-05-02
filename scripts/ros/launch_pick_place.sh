#!/bin/bash
# ============================================================
#  Script : Lance le Pick & Place MTC avec NETTOYAGE COMPLET
# ============================================================

echo "🧹 Nettoyage agressif des processus ROS..."
pkill -9 -f "ros2" 2>/dev/null || true
pkill -9 -f "move_group" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "controller_manager" 2>/dev/null || true
pkill -9 -f "pick_place_node" 2>/dev/null || true
sleep 2

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WORKSPACE="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace colcon introuvable."
  exit 1
}
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

# Evite le crash rviz2 "GLIBC_PRIVATE" quand une libpthread de snap est injectee.
clean_ld_library_path=""
IFS=':' read -ra _ld_parts <<< "${LD_LIBRARY_PATH:-}"
for _p in "${_ld_parts[@]}"; do
  [[ -z "${_p}" ]] && continue
  [[ "${_p}" == /snap/core20/current/lib/x86_64-linux-gnu* ]] && continue
  [[ "${_p}" == /snap/core22/current/lib/x86_64-linux-gnu* ]] && continue
  if [[ -z "${clean_ld_library_path}" ]]; then
    clean_ld_library_path="${_p}"
  else
    clean_ld_library_path="${clean_ld_library_path}:${_p}"
  fi
done
export LD_LIBRARY_PATH="${clean_ld_library_path}"
unset LD_PRELOAD
unset SNAP SNAP_NAME SNAP_INSTANCE_NAME SNAP_LIBRARY_PATH SNAP_COOKIE SNAP_CONTEXT
unset SNAP_USER_COMMON SNAP_USER_DATA SNAP_DATA SNAP_COMMON SNAP_REAL_HOME SNAP_EUID SNAP_UID
unset GTK_PATH GTK_EXE_PREFIX GTK_MODULES

ORDRE="${1:-run}"

echo "=========================================="
echo "  🦾 Pick & Place MTC — ordre: $ORDRE"
echo "  🚀 Lancement global (MoveGroup + MTC + RViz)"
echo "=========================================="

# On ne lance PAS launch_demo.sh. pick_place_demo.launch.py fait TOUT.
export LIBGL_ALWAYS_SOFTWARE=1
ros2 launch mtc_tutorial pick_place_demo.launch.py \
  "command:=$ORDRE" \
  use_planning_scene_tables:=true \
  enable_hri_scene:=false \
  use_rviz_target_pose:=false \
  wait_for_rviz_target_sec:=0.0 \
  object_x:=0.28 object_y:=0.20 \
  place_x:=0.28 place_y:=-0.20 \
  place_height_offset:=0.015 \
  force_motion_on_failure:=false
