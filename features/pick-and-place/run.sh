#!/usr/bin/env bash
# Démo pick & place MTC (nécessite RViz / move_group déjà lancés selon le guide).
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS"
# shellcheck source=/dev/null
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
exec ros2 launch mtc_tutorial pick_place_demo.launch.py "$@"
