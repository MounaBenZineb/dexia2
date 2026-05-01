#!/bin/bash
set -euo pipefail

source /opt/ros/humble/setup.bash
source /home/bessma/Desktop/ws_moveit/install/setup.bash

# Optionnels: override depuis CLI
OBJECT_X="${1:-0.30}"
OBJECT_Y="${2:-0.15}"
OBJECT_Z="${3:-0.0525}"
PLACE_X="${4:-0.30}"
PLACE_Y="${5:--0.15}"
PLACE_Z="${6:-0.0525}"

ros2 launch dexia_pick_and_place mtc_demo.launch.py \
  object_x:="${OBJECT_X}" \
  object_y:="${OBJECT_Y}" \
  object_z:="${OBJECT_Z}" \
  place_x:="${PLACE_X}" \
  place_y:="${PLACE_Y}" \
  place_z:="${PLACE_Z}"
