"""Shared Dexia URDF joint -> PCA9685 servo index + degree mapping.

Angle policy for arm joints (joint_1..joint_6):
- Interface / MoveIt sends radians where 0 rad is neutral.
- Servo neutral is 90 deg.
- Conversion is explicit: servo_deg = 90 + interface_deg.
  (after clamping interface angle to [-90 deg, +90 deg])
"""

from __future__ import annotations

import math
from typing import Dict


ARM_HALF_RANGE_RAD = math.pi / 2.0


def arm_joint_limits_tuple() -> tuple[float, float]:
    h = ARM_HALF_RANGE_RAD
    return (-h, h)


_lo, _hi = arm_joint_limits_tuple()


def _limits_for_joint(joint_name: str) -> tuple[float, float]:
    if joint_name == "joint_7_left":
        return (0.0, 0.02)
    return (-ARM_HALF_RANGE_RAD, ARM_HALF_RANGE_RAD)


JOINT_ORDER: tuple[str, ...] = (
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
    "joint_5",
    "joint_6",
    "joint_7_left",
)

# Keep in sync with src/moveit_bridge/moveit_bridge/dexia_servo_mapping.py
JOINT_TO_SERVO: Dict[str, int] = {
    "joint_1": 7,
    "joint_2": 6,
    "joint_3": 5,
    "joint_4": 4,
    "joint_5": 3,
    "joint_6": 2,
    "joint_7_left": 1,
}

JOINT_LIMITS: Dict[str, tuple[float, float]] = {
    "joint_1": (_lo, _hi),
    "joint_2": (_lo, _hi),
    "joint_3": (_lo, _hi),
    "joint_4": (_lo, _hi),
    "joint_5": (_lo, _hi),
    "joint_6": (_lo, _hi),
    "joint_7_left": (0.0, 0.02),
}

JOINT_INVERT: Dict[str, bool] = {
    "joint_1": False,
    "joint_2": True,
    "joint_3": True,
    "joint_4": True,
    "joint_5": True,
    "joint_6": True,
    "joint_7_left": True,
}

DEFAULT_JOINT_DEG_OFFSET: Dict[str, float] = {j: 0.0 for j in JOINT_ORDER}


def joint_to_deg(
    value: float,
    joint_name: str,
    *,
    deg_offsets: Dict[str, float] | None = None,
    deg_scales: Dict[str, float] | None = None,
) -> float:
    lo, hi = _limits_for_joint(joint_name)
    off = (deg_offsets or DEFAULT_JOINT_DEG_OFFSET).get(joint_name, 0.0)
    sc = 1.0
    if deg_scales is not None:
        sc = float(deg_scales.get(joint_name, 1.0))
        sc = max(0.2, min(3.0, sc))
    if hi <= lo:
        return max(0.0, min(180.0, 90.0 + off))

    clamped = max(lo, min(hi, float(value)))
    if joint_name == "joint_7_left":
        ratio = (clamped - lo) / (hi - lo)
        if JOINT_INVERT.get(joint_name, False):
            ratio = 1.0 - ratio
        deg = 180.0 * ratio + off
        return max(0.0, min(180.0, round(deg, 1)))

    deg = 90.0 + math.degrees(clamped) * sc + off
    if JOINT_INVERT.get(joint_name, False):
        deg = 180.0 - deg
    return max(0.0, min(180.0, round(deg, 1)))
