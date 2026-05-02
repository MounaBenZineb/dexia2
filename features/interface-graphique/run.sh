#!/usr/bin/env bash
# Lance l'interface graphique DeXia (PySide6).
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS/applications/interface-graphique/interface_dexia"
# shellcheck source=/dev/null
if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export DEXIA_WORKSPACE="${DEXIA_WORKSPACE:-$WS}"
export DEXIA_FORCE_X11="${DEXIA_FORCE_X11:-1}"
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
exec python3 dexia_robot_interface/main.py "$@"
