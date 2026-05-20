"""Project 2D bounding boxes (eye-in-hand camera) to 3D points on the table plane."""

from __future__ import annotations

import math
from typing import Iterable, Optional, Sequence

import numpy as np

from geometry_msgs.msg import Pose


def _rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]])
    ry = np.array([[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]])
    rz = np.array([[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _pose_to_matrix(pose: Pose) -> np.ndarray:
    t = np.array([pose.position.x, pose.position.y, pose.position.z], dtype=float)
    qx, qy, qz, qw = (
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
    )
    # Quaternion to rotation matrix
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    r = np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )
    tmat = np.eye(4)
    tmat[:3, :3] = r
    tmat[:3, 3] = t
    return tmat


def _matrix_from_xyz_rpy(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    tmat = np.eye(4)
    tmat[:3, :3] = _rpy_to_matrix(float(rpy[0]), float(rpy[1]), float(rpy[2]))
    tmat[:3, 3] = [float(xyz[0]), float(xyz[1]), float(xyz[2])]
    return tmat


def bbox_center_percent(obj: dict) -> tuple[float, float]:
    """Centre de la bbox en pourcentage image (0–100)."""
    x_min = float(obj.get("x_min", 0.0))
    y_min = float(obj.get("y_min", 0.0))
    x_max = float(obj.get("x_max", 100.0))
    y_max = float(obj.get("y_max", 100.0))
    return (x_min + x_max) * 0.5, (y_min + y_max) * 0.5


def camera_ray_direction_normalized(
    u_pct: float,
    v_pct: float,
    *,
    fov_h_deg: float,
    fov_v_deg: float,
) -> np.ndarray:
    """
    Direction du rayon dans le repère camera_link (ROS : x droite, y bas, z avant).
    u_pct, v_pct : centre pixel en % (0–100).
    """
    u = (float(u_pct) / 100.0) - 0.5
    v = (float(v_pct) / 100.0) - 0.5
    tan_h = math.tan(math.radians(fov_h_deg) * 0.5)
    tan_v = math.tan(math.radians(fov_v_deg) * 0.5)
    x = 2.0 * u * tan_h
    y = 2.0 * v * tan_v
    z = 1.0
    d = np.array([x, y, z], dtype=float)
    n = float(np.linalg.norm(d))
    if n < 1e-9:
        return np.array([0.0, 0.0, 1.0])
    return d / n


def intersect_ray_with_plane_z(
    origin: np.ndarray,
    direction: np.ndarray,
    plane_z: float,
) -> Optional[np.ndarray]:
    """Intersection rayon / plan horizontal z = plane_z."""
    oz = float(origin[2])
    dz = float(direction[2])
    if abs(dz) < 1e-9:
        return None
    t = (float(plane_z) - oz) / dz
    if t < 0.0:
        return None
    return origin + t * direction


def grasp_frame_to_camera_matrix(
    grasp_pose: Pose,
    camera_offset_xyz: Sequence[float],
    camera_offset_rpy: Sequence[float],
) -> np.ndarray:
    """T_world_camera = T_world_grasp @ T_grasp_camera."""
    t_world_grasp = _pose_to_matrix(grasp_pose)
    t_grasp_cam = _matrix_from_xyz_rpy(camera_offset_xyz, camera_offset_rpy)
    return t_world_grasp @ t_grasp_cam


def project_bbox_to_table(
    obj: dict,
    grasp_pose: Pose,
    *,
    table_height_m: float,
    fov_h_deg: float,
    fov_v_deg: float,
    camera_offset_xyz: Sequence[float],
    camera_offset_rpy: Sequence[float],
    target_offset_xyz: Sequence[float] = (0.0, 0.0, 0.0),
) -> Optional[tuple[float, float, float]]:
    """
    Projette le centre de la bbox 2D sur le plan de la table (z = table_height_m).

    Returns (x, y, z) in world/planning frame or None if ray does not hit the plane.
    """
    u, v = bbox_center_percent(obj)
    ray_cam = camera_ray_direction_normalized(u, v, fov_h_deg=fov_h_deg, fov_v_deg=fov_v_deg)

    t_wc = grasp_frame_to_camera_matrix(grasp_pose, camera_offset_xyz, camera_offset_rpy)
    origin = t_wc[:3, 3]
    direction = t_wc[:3, :3] @ ray_cam
    direction = direction / max(1e-9, float(np.linalg.norm(direction)))

    hit = intersect_ray_with_plane_z(origin, direction, table_height_m)
    if hit is None:
        return None

    ox, oy, oz = (float(target_offset_xyz[0]), float(target_offset_xyz[1]), float(target_offset_xyz[2]))
    return (float(hit[0]) + ox, float(hit[1]) + oy, float(hit[2]) + oz)


def _normalize_name_token(text: str) -> str:
    """Minuscules, sans accents, pluriel simple en -s."""
    import unicodedata

    s = unicodedata.normalize("NFD", text.strip().lower())
    s = "".join(c for c in s if unicodedata.category(c) != "Mn")
    if len(s) > 3 and s.endswith("s") and not s.endswith("ss"):
        s = s[:-1]
    return s


def find_object_by_name(objects: Iterable[dict], query: str) -> Optional[dict]:
    """Recherche insensible à la casse / accents / pluriel sur name, name_en, name_fr."""
    q = _normalize_name_token(query)
    if not q:
        return None
    for obj in objects:
        for key in ("name", "name_en", "name_fr"):
            val = str(obj.get(key, "")).strip()
            if not val:
                continue
            norm = _normalize_name_token(val)
            if q == norm or q in norm or norm in q:
                return obj
    return None
