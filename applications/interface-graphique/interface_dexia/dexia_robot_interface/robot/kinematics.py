"""Kinematics helpers and URDF loading utilities."""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass
from typing import Any, Optional

import numpy as np


@dataclass
class JointState6:
    """Six revolute joint positions in radians."""

    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    j5: float = 0.0
    j6: float = 0.0

    def as_list(self) -> list[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6]

    @classmethod
    def from_list(cls, joints: list[float]) -> "JointState6":
        if len(joints) != 6:
            raise ValueError("Expected 6 joint values")
        return cls(*joints)


@dataclass
class JointStateArm:
    """6 articulations (rad) + ouverture pince (m), aligné sur ``robot.urdf`` (``joint_7_left``)."""

    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    j5: float = 0.0
    j6: float = 0.0
    gripper_m: float = 0.0

    def as_list(self) -> list[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6, self.gripper_m]

    @classmethod
    def from_list(cls, joints: list[float]) -> "JointStateArm":
        if len(joints) >= 7:
            return cls(*joints[:7])
        if len(joints) == 6:
            return cls(*joints, 0.0)
        raise ValueError("Expected 6 or 7 joint values")


def _rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def _rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


def simple_6dof_forward_kinematics(
    joints_rad: list[float],
    link_lengths_m: Optional[list[float]] = None,
) -> tuple[np.ndarray, np.ndarray]:
    """
    Lightweight analytic FK for a serial chain (approximate Ned2-like layout).

    Returns (position_xyz, rotation_matrix_3x3) for the end-effector in base frame.
    """

    if len(joints_rad) != 6:
        raise ValueError("Expected 6 joints")
    if link_lengths_m is None:
        link_lengths_m = [0.0525, 0.11, 0.11, 0.065, 0.065, 0.065]

    T = np.eye(4)
    T[2, 3] = 0.0525

    axes = ["z", "y", "y", "y", "z", "y"]
    for i in range(6):
        ang = joints_rad[i]
        if axes[i] == "z":
            R = _rot_z(ang)
        elif axes[i] == "y":
            R = _rot_y(ang)
        else:
            R = _rot_x(ang)
        Ti = np.eye(4)
        Ti[:3, :3] = R
        if i < len(link_lengths_m):
            Ti[0, 3] = link_lengths_m[i]
        T = T @ Ti

    pos = T[:3, 3]
    return pos, T[:3, :3]


def end_effector_pose_from_resolved_urdf(
    joints: list[float],
    *,
    urdf_path: Optional[str] = None,
    ee_link: str = "grasp_frame",
) -> tuple[np.ndarray, np.ndarray] | None:
    """
    FK identique à la vue 3D / ``urdf_scene`` (axes et origines du URDF).

    ``joints`` : au moins 6 angles (rad) ; 7ᵉ valeur optionnelle = ouverture pince (m),
    comme ``joint_7_left`` dans ``robot.urdf``.

    Retourne ``None`` si aucun URDF valide (l’appelant peut alors utiliser
    ``simple_6dof_forward_kinematics`` pour un repli grossier).
    """

    from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path
    from dexia_robot_interface.robot.urdf_scene import end_effector_pose_from_urdf

    path = (urdf_path or "").strip() or resolve_default_urdf_path()
    if not path or not os.path.isfile(path):
        return None
    if len(joints) < 6:
        return None
    j7 = list(joints[:7]) if len(joints) >= 7 else list(joints[:6]) + [0.0]
    return end_effector_pose_from_urdf(path, j7, ee_link=ee_link)


def rpy_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation R = Rz(yaw) @ Ry(pitch) @ Rx(roll), aligné sur ``urdf_scene._rpy_to_R``."""

    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]], dtype=float)
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]], dtype=float)
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    return rz @ ry @ rx


def rotation_matrix_to_quaternion(R: np.ndarray) -> tuple[float, float, float, float]:
    """Quaternion (x, y, z, w) pour ``geometry_msgs.msg.Quaternion``."""

    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    return x / n, y / n, z / n, w / n


def rpy_to_quaternion_xyzw(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """RPY (rad) → quaternion (x,y,z,w), même convention que ``rpy_to_rotation_matrix``."""

    return rotation_matrix_to_quaternion(rpy_to_rotation_matrix(roll, pitch, yaw))


def rotation_matrix_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    """Roll, pitch, yaw (XYZ intrinsic) from rotation matrix."""
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6
    if not singular:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return roll, pitch, yaw


def load_urdf_joint_limits(urdf_path: str) -> dict[str, dict[str, float]]:
    """
    Minimal URDF parsing for joint limits without extra deps.

    Returns {joint_name: {"lower": rad, "upper": rad}} for revolute / continuous joints.
    """
    full = load_urdf_joint_limits_full(urdf_path)
    return {
        k: {"lower": float(v["lower"]), "upper": float(v["upper"])}
        for k, v in full.items()
        if v.get("type") in ("revolute", "continuous")
    }


def load_urdf_joint_limits_full(urdf_path: str) -> dict[str, dict[str, float | str]]:
    """
    Limites URDF : ``revolute`` / ``continuous`` en rad, ``prismatic`` en mètres.

    Retourne ``{name: {"lower", "upper", "type"}}``.
    """

    try:
        import xml.etree.ElementTree as ET

        tree = ET.parse(urdf_path)
        root = tree.getroot()
        out: dict[str, dict[str, float | str]] = {}
        for joint in root.findall("joint"):
            jtype = joint.get("type") or ""
            if jtype not in ("revolute", "continuous", "prismatic"):
                continue
            name = joint.get("name")
            limit = joint.find("limit")
            if name is None or limit is None:
                continue
            lower = float(limit.get("lower", "0"))
            upper = float(limit.get("upper", "0"))
            out[name] = {"lower": lower, "upper": upper, "type": jtype}
        return out
    except Exception:
        return {}


def save_joint_cache(path: str, joints: list[float]) -> None:
    payload = {"joints": joints, "stamp": None}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)


def load_joint_cache(path: str) -> Optional[list[float]]:
    if not os.path.isfile(path):
        return None
    with open(path, encoding="utf-8") as f:
        data: Any = json.load(f)
    joints = data.get("joints")
    if isinstance(joints, list) and len(joints) == 6:
        return [float(x) for x in joints]
    return None
