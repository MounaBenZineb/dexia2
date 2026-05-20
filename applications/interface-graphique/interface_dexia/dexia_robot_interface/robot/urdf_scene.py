"""
Chaîne cinématique et géométrie visuelle depuis un URDF (usage affichage OpenGL local).

Convention proche de ROS : transform parent→enfant = origin_du_joint @ motion(q).
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np

from dexia_robot_interface.robot.stl_io import load_binary_stl_vertices
from dexia_robot_interface.robot.urdf_paths import find_colcon_workspace_root


def _rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cx, sx = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(pitch), math.sin(pitch)
    cz, sz = math.cos(yaw), math.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]], dtype=float)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]], dtype=float)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]], dtype=float)
    return Rz @ Ry @ Rx


def _T_from_xyz_rpy(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = _rpy_to_R(rpy[0], rpy[1], rpy[2])
    T[0, 3], T[1, 3], T[2, 3] = xyz
    return T


def _parse_xyz(s: str) -> tuple[float, float, float]:
    parts = s.split()
    if len(parts) < 3:
        return (0.0, 0.0, 0.0)
    return (float(parts[0]), float(parts[1]), float(parts[2]))


def _axis_vec(elem: Optional[ET.Element]) -> np.ndarray:
    """
    URDF standard: ``<axis xyz=\"a b c\"/>`` — les composantes sont dans l'attribut ``xyz``,
    pas dans le texte de l'élément (souvent vide). Lire les deux pour compatibilité.
    """
    if elem is None:
        return np.array([0.0, 0.0, 1.0])

    def _from_parts(parts: list[str]) -> Optional[np.ndarray]:
        if len(parts) < 3:
            return None
        try:
            v = np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=float)
        except (ValueError, TypeError):
            return None
        n = float(np.linalg.norm(v))
        if n < 1e-9:
            return None
        return v / n

    xyz_attr = elem.get("xyz")
    if xyz_attr and str(xyz_attr).strip():
        v = _from_parts(str(xyz_attr).split())
        if v is not None:
            return v
    if elem.text and str(elem.text).strip():
        v = _from_parts(str(elem.text).split())
        if v is not None:
            return v
    return np.array([0.0, 0.0, 1.0])


def _rot_vec_to_R(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
            [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
            [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
        ],
        dtype=float,
    )


@dataclass
class ParsedJoint:
    name: str
    jtype: str
    parent: str
    child: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    axis: np.ndarray
    mimic_joint: Optional[str] = None
    mimic_mult: float = 1.0
    mimic_off: float = 0.0


@dataclass
class VisualGeom:
    """Un maillage visuel dans le repère du link (après origin du visual)."""

    link_name: str
    T_visual: np.ndarray  # 4x4 link_from_mesh
    scale: float
    mesh_path: str
    vertices_tris: np.ndarray = field(default_factory=lambda: np.zeros((0, 3, 3), dtype=np.float32))


def _triangulate_box(sx: float, sy: float, sz: float) -> np.ndarray:
    """URDF ``box`` : centré à l’origine, ``size`` = longueurs complètes. (T, 3, 3) float32."""
    hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
    tri: list[list[list[float]]] = []

    def t(a: tuple[float, float, float], b: tuple[float, float, float], c: tuple[float, float, float]) -> None:
        tri.append([list(a), list(b), list(c)])

    # 12 triangles, normales vers l’extérieur.
    t((-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz))
    t((-hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz))
    t((-hx, hy, -hz), (-hx, -hy, -hz), (hx, -hy, -hz))
    t((-hx, hy, -hz), (hx, -hy, -hz), (hx, hy, -hz))
    t((-hx, hy, -hz), (-hx, hy, hz), (hx, hy, hz))
    t((-hx, hy, -hz), (hx, hy, hz), (hx, hy, -hz))
    t((-hx, -hy, -hz), (hx, -hy, -hz), (hx, -hy, hz))
    t((-hx, -hy, -hz), (hx, -hy, hz), (-hx, -hy, hz))
    t((hx, -hy, -hz), (hx, -hy, hz), (hx, hy, hz))
    t((hx, -hy, -hz), (hx, hy, hz), (hx, hy, -hz))
    t((-hx, -hy, hz), (-hx, hy, hz), (-hx, hy, -hz))
    t((-hx, -hy, hz), (-hx, hy, -hz), (-hx, -hy, -hz))
    return np.asarray(tri, dtype=np.float32)


def _triangulate_cylinder(radius: float, length: float, n_seg: int = 22) -> np.ndarray:
    """URDF ``cylinder`` : axe Z, centré. (T, 3, 3) float32."""
    z0 = -length * 0.5
    z1 = length * 0.5
    tris: list[list[list[float]]] = []
    t = tris.append
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        x0, y0 = radius * math.cos(a0), radius * math.sin(a0)
        x1, y1 = radius * math.cos(a1), radius * math.sin(a1)
        t([[x0, y0, z0], [x1, y1, z0], [x1, y1, z1]])
        t([[x0, y0, z0], [x1, y1, z1], [x0, y0, z1]])
    for i in range(n_seg):
        a0 = 2.0 * math.pi * i / n_seg
        a1 = 2.0 * math.pi * (i + 1) / n_seg
        x0, y0 = radius * math.cos(a0), radius * math.sin(a0)
        x1, y1 = radius * math.cos(a1), radius * math.sin(a1)
        t([[0.0, 0.0, z1], [x0, y0, z1], [x1, y1, z1]])
        t([[0.0, 0.0, z0], [x1, y1, z0], [x0, y0, z0]])
    return np.asarray(tris, dtype=np.float32)


def resolve_package_path(uri: str) -> Optional[Path]:
    """``package://pkg/rel`` → chemin disque via workspace colcon."""
    m = re.match(r"package://([^/]+)/(.+)", uri.replace("\\", "/"))
    if not m:
        if uri.startswith("file://"):
            return Path(uri[7:])
        return None
    pkg, rel = m.group(1), m.group(2)
    ws = find_colcon_workspace_root()
    if ws is None:
        return None
    cand = ws / "src" / pkg / rel
    if cand.is_file():
        return cand
    inst = ws / "install" / pkg / "share" / pkg / rel
    if inst.is_file():
        return inst
    return None


@dataclass
class DexiaUrdfArmModel:
    urdf_path: Path
    joints: list[ParsedJoint]
    visuals: list[VisualGeom]
    root_link: str = "base_link"

    def link_poses(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        """Pose monde 4x4 pour chaque link (nom ROS)."""
        # Ordre : BFS depuis root_link
        children: dict[str, list[ParsedJoint]] = {}
        for j in self.joints:
            children.setdefault(j.parent, []).append(j)

        Ts: dict[str, np.ndarray] = {self.root_link: np.eye(4)}
        stack = [self.root_link]
        order_links = [self.root_link]
        while stack:
            p = stack.pop()
            for j in children.get(p, []):
                if j.child in Ts:
                    continue
                T_parent = Ts[p]
                T0 = _T_from_xyz_rpy(j.origin_xyz, j.origin_rpy)
                if j.jtype in ("revolute", "continuous"):
                    if j.mimic_joint:
                        qv = q.get(j.mimic_joint, 0.0) * j.mimic_mult + j.mimic_off
                    else:
                        qv = q.get(j.name, 0.0)
                    R = _rot_vec_to_R(j.axis, qv)
                    Tm = np.eye(4)
                    Tm[:3, :3] = R
                elif j.jtype == "prismatic":
                    if j.mimic_joint:
                        dv = q.get(j.mimic_joint, 0.0) * j.mimic_mult + j.mimic_off
                    else:
                        dv = q.get(j.name, 0.0)
                    Tm = np.eye(4)
                    Tm[:3, 3] = j.axis * dv
                elif j.jtype == "fixed":
                    Tm = np.eye(4)
                else:
                    Tm = np.eye(4)
                Ts[j.child] = T_parent @ T0 @ Tm
                order_links.append(j.child)
                stack.append(j.child)
        return Ts


def parse_urdf_arm(urdf_path: str) -> DexiaUrdfArmModel:
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    joints: list[ParsedJoint] = []
    for joint in root.findall("joint"):
        name = joint.get("name") or ""
        jtype = joint.get("type") or "fixed"
        p_el = joint.find("parent")
        c_el = joint.find("child")
        if p_el is None or c_el is None:
            continue
        parent = p_el.get("link") or ""
        child = c_el.get("link") or ""
        orig = joint.find("origin")
        if orig is not None:
            xyz = _parse_xyz(orig.get("xyz", "0 0 0"))
            rpy = _parse_xyz(orig.get("rpy", "0 0 0"))
        else:
            xyz, rpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        axis_el = joint.find("axis")
        axis = _axis_vec(axis_el)
        mj = joint.find("mimic")
        mimic_joint = None
        mimic_mult, mimic_off = 1.0, 0.0
        if mj is not None:
            mimic_joint = mj.get("joint")
            mimic_mult = float(mj.get("multiplier", "1"))
            mimic_off = float(mj.get("offset", "0"))

        joints.append(
            ParsedJoint(
                name=name,
                jtype=jtype,
                parent=parent,
                child=child,
                origin_xyz=xyz,
                origin_rpy=rpy,
                axis=axis,
                mimic_joint=mimic_joint,
                mimic_mult=mimic_mult,
                mimic_off=mimic_off,
            )
        )

    visuals: list[VisualGeom] = []
    for link in root.findall("link"):
        lname = link.get("name") or ""
        for vis in link.findall("visual"):
            geom = vis.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            box_el = geom.find("box")
            cyl_el = geom.find("cylinder")
            vtri = np.zeros((0, 3, 3), dtype=np.float32)
            mesh_path = ""
            scale = 1.0

            if mesh_el is not None:
                fn = mesh_el.get("filename") or ""
                sc = mesh_el.get("scale", "1 1 1")
                try:
                    sp = sc.split()
                    sx, sy, sz = float(sp[0]), float(sp[1]), float(sp[2])
                except (ValueError, TypeError, IndexError):
                    sx = sy = sz = 1.0
                scale = (sx + sy + sz) / 3.0
                path_resolved = resolve_package_path(fn)
                mesh_path = str(path_resolved) if path_resolved is not None else ""
                vtri = load_binary_stl_vertices(mesh_path) if mesh_path and Path(mesh_path).is_file() else np.zeros((0, 3, 3), dtype=np.float32)
                if vtri.size:
                    vtri[:, :, 0] *= np.float32(sx)
                    vtri[:, :, 1] *= np.float32(sy)
                    vtri[:, :, 2] *= np.float32(sz)
            elif box_el is not None:
                parts = (box_el.get("size") or "1 1 1").split()
                try:
                    bx, by, bz = float(parts[0]), float(parts[1]), float(parts[2])
                except (ValueError, TypeError, IndexError):
                    bx = by = bz = 1.0
                vtri = _triangulate_box(bx, by, bz)
            elif cyl_el is not None:
                try:
                    r = float(cyl_el.get("radius") or "0.01")
                    le = float(cyl_el.get("length") or "0.01")
                except (ValueError, TypeError):
                    r, le = 0.01, 0.01
                vtri = _triangulate_cylinder(r, le)
            else:
                continue

            vorig = vis.find("origin")
            if vorig is not None:
                vxyz = _parse_xyz(vorig.get("xyz", "0 0 0"))
                vrpy = _parse_xyz(vorig.get("rpy", "0 0 0"))
            else:
                vxyz, vrpy = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
            T_vis = _T_from_xyz_rpy(vxyz, vrpy)
            visuals.append(
                VisualGeom(
                    link_name=lname,
                    T_visual=T_vis,
                    scale=scale,
                    mesh_path=mesh_path,
                    vertices_tris=vtri,
                )
            )

    return DexiaUrdfArmModel(
        urdf_path=Path(urdf_path),
        joints=joints,
        visuals=visuals,
        root_link="base_link",
    )


# Cache parse URDF (télémétrie / cohérence FK)
_urdf_model_cache: dict[str, DexiaUrdfArmModel] = {}
# Préfixe : invalider le cache après correction du parsing ``<axis xyz=\"...\"/>``.
_URDF_MODEL_CACHE_KEY_PREFIX = "axis_attr_v1:"


def get_cached_urdf_model(urdf_path: str) -> DexiaUrdfArmModel | None:
    ck = _URDF_MODEL_CACHE_KEY_PREFIX + urdf_path
    if ck in _urdf_model_cache:
        return _urdf_model_cache[ck]
    try:
        m = parse_urdf_arm(urdf_path)
        _urdf_model_cache[ck] = m
        return m
    except Exception:
        return None


def get_revolute_joint_axes(urdf_path: str) -> dict[str, np.ndarray]:
    """
    Vecteurs d'axe unitaires depuis le URDF (élément ``<axis xyz=\"...\"/>``),
    pour chaque joint ``revolute`` / ``continuous``. Clé = nom du joint.
    C'est la même donnée que RViz / robot_state_publisher utilisent pour l'animation.
    """
    model = get_cached_urdf_model(urdf_path)
    if model is None:
        return {}
    out: dict[str, np.ndarray] = {}
    for j in model.joints:
        if j.jtype not in ("revolute", "continuous"):
            continue
        v = np.asarray(j.axis, dtype=float).reshape(3)
        n = float(np.linalg.norm(v))
        if n < 1e-12:
            continue
        out[j.name] = (v / n).copy()
    return out


def urdf_axis_dominant_label(axis: np.ndarray) -> str:
    """Lettre X, Y ou Z du terme dominant (|composante| max), pour libellés compacts."""
    a = np.asarray(axis, dtype=float).flatten()
    n = float(np.linalg.norm(a))
    if n < 1e-12:
        return "?"
    a = np.abs(a / n)
    return ("X", "Y", "Z")[int(np.argmax(a))]


def joint_motion_tooltip_fr(joint_name: str, axis_unit: np.ndarray) -> str:
    ax = np.asarray(axis_unit, dtype=float).flatten()
    return (
        f"{joint_name} : rotation autour de l'axe ({ax[0]:.2f}, {ax[1]:.2f}, {ax[2]:.2f}) "
        f"dans le repère du lien parent — identique à RViz / MoveIt (SRDF + URDF)."
    )


def end_effector_pose_from_urdf(
    urdf_path: str,
    joints7: list[float],
    ee_link: str = "grasp_frame",
) -> tuple[np.ndarray, np.ndarray] | None:
    """
    Pose (position 3D, rotation 3x3) du repère ``ee_link`` dans la base, via la même FK que la vue 3D.

    ``joints7`` : 6 angles (rad) + ouverture pince (m).
    """
    if len(joints7) < 6:
        return None
    model = get_cached_urdf_model(urdf_path)
    if model is None:
        return None
    while len(joints7) < 7:
        joints7 = list(joints7) + [0.0]
    q = default_joint_map(
        joints7[0],
        joints7[1],
        joints7[2],
        joints7[3],
        joints7[4],
        joints7[5],
        joints7[6],
    )
    Ts = model.link_poses(q)
    T = Ts.get(ee_link)
    if T is None:
        return None
    return T[:3, 3].copy(), T[:3, :3].copy()


def default_joint_map(
    j1: float,
    j2: float,
    j3: float,
    j4: float,
    j5: float,
    j6: float,
    gripper_m: float,
) -> dict[str, float]:
    """Mappe les 7 valeurs interface → noms URDF (``joint_7_right`` suit le mimic côté FK)."""
    g = max(0.0, min(0.02, float(gripper_m)))
    return {
        "joint_1": j1,
        "joint_2": j2,
        "joint_3": j3,
        "joint_4": j4,
        "joint_5": j5,
        "joint_6": j6,
        "joint_7_left": g,
    }
