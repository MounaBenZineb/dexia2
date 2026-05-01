#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="/opt/ros/humble/setup.bash"
LOCAL_SETUP="$ROOT_DIR/install/setup.bash"
RVIZ_FILE="$ROOT_DIR/install/share/cv_franka_bridge/config/integrate_servo.rviz"

if [[ ! -f "$LOCAL_SETUP" ]]; then
  echo "Missing $LOCAL_SETUP. Build the workspace first."
  exit 1
fi

if [[ ! -f "$RVIZ_FILE" ]]; then
  echo "Missing $RVIZ_FILE. Build/install cv_franka_bridge first."
  exit 1
fi

exec env -i \
  HOME="$HOME" \
  USER="${USER:-user}" \
  LOGNAME="${LOGNAME:-${USER:-user}}" \
  SHELL="/bin/bash" \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  LANG="${LANG:-C.UTF-8}" \
  DISPLAY="${DISPLAY:-}" \
  XAUTHORITY="${XAUTHORITY:-}" \
  TERM="${TERM:-xterm-256color}" \
  XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}" \
  bash -lc "source \"$ROS_SETUP\" && source \"$LOCAL_SETUP\" && ros2 launch franka_teleop franka_rviz.launch.py use_fake_hardware:=true use_rviz:=true rviz_file:=\"$RVIZ_FILE\""
