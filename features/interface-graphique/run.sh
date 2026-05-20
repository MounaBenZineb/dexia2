#!/usr/bin/env bash
# Lance l'interface graphique DeXia (PySide6).
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# Secrets locaux (ne pas versionner) : DEXIA_MONGODB_URI, DEXIA_INITIAL_ADMIN_*, etc.
_ENV_LOCAL="$WS/applications/interface-graphique/interface_dexia/.env.local"
if [ -f "$_ENV_LOCAL" ]; then
  set -a
  # shellcheck source=/dev/null
  source "$_ENV_LOCAL"
  set +a
fi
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
