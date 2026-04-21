"""Lightweight ROS 2 graph checks via ``ros2`` CLI (avoid duplicate TF / joint_states)."""

from __future__ import annotations

import re
import subprocess


def external_robot_state_publisher_running() -> bool:
    """True if another ``robot_state_publisher`` exists (not our ``dexia_rsp_embed_*``)."""
    try:
        out = subprocess.run(
            ["ros2", "node", "list"],
            capture_output=True,
            text=True,
            timeout=3.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    if out.returncode != 0 or not out.stdout:
        return False
    for line in out.stdout.splitlines():
        name = line.strip()
        if "robot_state_publisher" not in name:
            continue
        if "dexia_rsp_embed" in name:
            continue
        return True
    return False


def joint_states_publisher_count() -> int | None:
    """Return ``ros2 topic info`` publisher count, or None if unknown."""
    try:
        out = subprocess.run(
            ["ros2", "topic", "info", "/joint_states"],
            capture_output=True,
            text=True,
            timeout=3.0,
            check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    if out.returncode != 0 or not out.stdout:
        return None
    m = re.search(r"Publisher count:\s*(\d+)", out.stdout)
    if not m:
        return None
    try:
        return int(m.group(1))
    except ValueError:
        return None
