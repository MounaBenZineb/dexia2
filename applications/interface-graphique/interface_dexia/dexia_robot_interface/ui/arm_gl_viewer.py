"""Affichage 3D du bras depuis l’URDF (OpenGL local, sans RViz)."""

from __future__ import annotations

import ctypes
import math
import os
from typing import Any, Optional, Tuple

import numpy as np
from PySide6.QtCore import QPoint, Qt
from PySide6.QtGui import QSurfaceFormat
from PySide6.QtOpenGLWidgets import QOpenGLWidget

from dexia_robot_interface.robot.sim_scene_limits import clamp_simulation_object_for_gripper
from dexia_robot_interface.robot.urdf_scene import DexiaUrdfArmModel, default_joint_map, parse_urdf_arm

try:
    from OpenGL.GL import (  # type: ignore
        GL_AMBIENT,
        GL_AMBIENT_AND_DIFFUSE,
        GL_BLEND,
        GL_COLOR_BUFFER_BIT,
        GL_DEPTH_BUFFER_BIT,
        GL_DEPTH_TEST,
        GL_DIFFUSE,
        GL_EMISSION,
        GL_FLOAT,
        GL_FASTEST,
        GL_FRONT_AND_BACK,
        GL_LIGHT0,
        GL_LIGHT1,
        GL_LIGHTING,
        GL_LIGHT_MODEL_AMBIENT,
        GL_LIGHT_MODEL_LOCAL_VIEWER,
        GL_LINES,
        GL_MODELVIEW,
        GL_MULTISAMPLE,
        GL_NORMALIZE,
        GL_POSITION,
        GL_PROJECTION,
        GL_SHININESS,
        GL_LINE_SMOOTH,
        GL_ONE_MINUS_SRC_ALPHA,
        GL_SRC_ALPHA,
        GL_LINE_SMOOTH_HINT,
        GL_SMOOTH,
        GL_SPECULAR,
        GL_TRUE,
        GL_TRIANGLES,
        GL_NORMAL_ARRAY,
        GL_VERTEX_ARRAY,
        glBegin,
        glBlendFunc,
        glClear,
        glClearColor,
        glColor3f,
        glDisable,
        glDisableClientState,
        glDrawArrays,
        glEnable,
        glEnableClientState,
        glEnd,
        glHint,
        glLightfv,
        glLightModelfv,
        glLightModeli,
        glLineWidth,
        glLoadIdentity,
        glLoadMatrixf,
        glMaterialfv,
        glMatrixMode,
        glNormal3f,
        glPopMatrix,
        glPushMatrix,
        glRotatef,
        glScalef,
        glShadeModel,
        glTranslatef,
        glVertex3f,
        glViewport,
    )
    from OpenGL.GLU import gluPerspective  # type: ignore
    from OpenGL.raw.GL.VERSION.GL_1_1 import (  # type: ignore
        glNormalPointer as _glNormalPointer_raw,
        glVertexPointer as _glVertexPointer_raw,
    )

    _GL_OK = True
except ImportError:
    _GL_OK = False
    _glVertexPointer_raw = None  # type: ignore[misc, assignment]
    _glNormalPointer_raw = None  # type: ignore[misc, assignment]

try:
    from OpenGL.GLU import (  # type: ignore
        GLU_SMOOTH,
        gluCylinder,
        gluDeleteQuadric,
        gluNewQuadric,
        gluQuadricNormals,
        gluSphere,
    )

    _GLU_PRIMS_OK = True
except ImportError:
    _GLU_PRIMS_OK = False
    gluNewQuadric = None  # type: ignore[misc, assignment]
    gluSphere = None  # type: ignore[misc, assignment]
    gluCylinder = None  # type: ignore[misc, assignment]
    gluQuadricNormals = None  # type: ignore[misc, assignment]
    gluDeleteQuadric = None  # type: ignore[misc, assignment]
    GLU_SMOOTH = 0  # type: ignore[misc, assignment]


def _mat_col_major_f(M: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(M.T, dtype=np.float32).ravel()


def _look_at_world_to_eye(eye: np.ndarray, center: np.ndarray, world_up: np.ndarray) -> np.ndarray:
    """
    Même convention que gluLookAt (Mesa) : `p_eye = V @ p_world` (vecteur colonne homogène).
    Évite `glGetFloatv(GL_MODELVIEW_MATRIX)` qui force une synchro GPU (latence forte au drag / zoom).
    """
    eye = np.asarray(eye, dtype=np.float64)
    center = np.asarray(center, dtype=np.float64)
    f = center - eye
    fn = float(np.linalg.norm(f))
    if fn < 1e-12:
        f = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    else:
        f = f / fn
    up = np.asarray(world_up, dtype=np.float64)
    s = np.cross(f, up)
    sn = float(np.linalg.norm(s))
    if sn < 1e-12:
        s = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        s = s / sn
    u = np.cross(s, f)
    un = float(np.linalg.norm(u))
    if un >= 1e-12:
        u = u / un
    V = np.eye(4, dtype=np.float64)
    V[0, :3] = s
    V[1, :3] = u
    V[2, :3] = -f
    V[0, 3] = -float(np.dot(s, eye))
    V[1, 3] = -float(np.dot(u, eye))
    V[2, 3] = float(np.dot(f, eye))
    return V


# URDF (REP-103 : z « haut ») → OpenGL (y « haut » pour la vue / grille au sol).
# FOV vertical utilisé dans resizeGL (gluPerspective), cohérent avec _default_orbit_distance.
_PERSP_FOV_Y_DEG = 42.0
# Vue par défaut : profil 3/4 (comme RViz) — bras visible de la base à la pince.
# Az=45° (diagonale avant-gauche) + El=22° (légèrement surelevée, pas de haut).
_DEFAULT_CAM_AZ_DEG = 45.0
_DEFAULT_CAM_EL_DEG = 22.0

# Zoom exponentiel : une « cran » molette ≈ exp(±ZOOM_STEP_PER_NOTCH).
_ZOOM_STEP_PER_NOTCH = 0.11
# Molette « pixel » (trackpad) : même loi après normalisation ~80 px ≈ 1 cran.
_ZOOM_PIXELS_PER_NOTCH = 72.0


def _default_orbit_distance(cam_radius: float) -> float:
    """
    Distance caméra cohérente avec le FOV (~42°) et la taille du modèle.
    `cam_radius` est ~ demi-diagonale du nuage de points du bras (m).
    """
    r = float(max(cam_radius, 0.12))
    return float(np.clip(r * 1.9, 0.45, 14.0))


_B_URDF_TO_GL = np.array(
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


def _flat_mesh_from_tris(vertices_tris: np.ndarray) -> Tuple[np.ndarray, np.ndarray, int]:
    """Sommets et normales pour glDrawArrays (normale constante par triangle)."""
    tri = np.asarray(vertices_tris, dtype=np.float64)
    if tri.size == 0:
        z = np.zeros(0, dtype=np.float32)
        return z, z, 0
    a = tri[:, 1, :] - tri[:, 0, :]
    b = tri[:, 2, :] - tri[:, 0, :]
    n = np.cross(a, b)
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    ln = np.maximum(ln, 1e-12)
    n = (n / ln).astype(np.float32)
    verts = np.ascontiguousarray(tri.reshape(-1, 3), dtype=np.float32)
    norms = np.ascontiguousarray(np.repeat(n, 3, axis=0), dtype=np.float32)
    return verts, norms, int(verts.shape[0])


def _set_vertex_normal_pointers(verts: np.ndarray, norms: np.ndarray) -> None:
    """Pointeurs client sans le wrapper PyOpenGL (évite « no valid context » avec QOpenGLWidget)."""
    _glVertexPointer_raw(3, GL_FLOAT, 0, ctypes.c_void_p(verts.ctypes.data))
    _glNormalPointer_raw(GL_FLOAT, 0, ctypes.c_void_p(norms.ctypes.data))


def _palette_material(mesh_index: int) -> Tuple[list[float], list[float], float]:
    """Plastique / métal peint gris clair, légère variation entre maillons."""
    t = (mesh_index % 9) * 0.008
    base = 0.68 + t
    amb_diff = [base, base * 1.01, base * 1.02, 1.0]
    spec = [0.38, 0.38, 0.40, 1.0]
    shininess = 38.0
    return amb_diff, spec, shininess


def _draw_floor_grid_and_axes(
    V: np.ndarray,
    cx: float,
    cy_floor: float,
    cz: float,
    half: float,
) -> None:
    """Grille perspective + trépied RGB (référence type Niryo). Sans éclairage."""
    glDisable(GL_LIGHTING)
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
    glLineWidth(1.0)
    glHint(GL_LINE_SMOOTH_HINT, GL_FASTEST)
    glEnable(GL_LINE_SMOOTH)
    glMatrixMode(GL_MODELVIEW)
    glLoadMatrixf(_mat_col_major_f(V.astype(np.float32)))
    step = max(half / 14.0, 0.02)
    n = int(np.ceil(half / step))
    glBegin(GL_LINES)
    for i in range(-n, n + 1):
        x = cx + i * step
        major = i % 5 == 0
        if major:
            glColor3f(0.38, 0.40, 0.46)
        else:
            glColor3f(0.18, 0.20, 0.24)
        glVertex3f(x, cy_floor, cz - half)
        glVertex3f(x, cy_floor, cz + half)
        z = cz + i * step
        if major:
            glColor3f(0.38, 0.40, 0.46)
        else:
            glColor3f(0.18, 0.20, 0.24)
        glVertex3f(cx - half, cy_floor, z)
        glVertex3f(cx + half, cy_floor, z)
    glEnd()
    ax_len = max(half * 0.22, 0.08)
    glLineWidth(2.5)
    glBegin(GL_LINES)
    glColor3f(0.92, 0.28, 0.28)
    glVertex3f(cx, cy_floor, cz)
    glVertex3f(cx + ax_len, cy_floor, cz)
    glColor3f(0.28, 0.82, 0.38)
    glVertex3f(cx, cy_floor, cz)
    glVertex3f(cx, cy_floor + ax_len, cz)
    glColor3f(0.32, 0.45, 0.95)
    glVertex3f(cx, cy_floor, cz)
    glVertex3f(cx, cy_floor, cz + ax_len)
    glEnd()
    glDisable(GL_LINE_SMOOTH)
    glDisable(GL_BLEND)
    glLineWidth(1.0)


def _draw_solid_cube(half: float) -> None:
    """Cube centré à l’origine, arête = 2 * half (pour objets simulés)."""
    h = float(max(half, 1e-6))
    faces: list[tuple[tuple[float, float, float], list[tuple[float, float, float]]]] = [
        ((1.0, 0.0, 0.0), [(h, h, h), (h, h, -h), (h, -h, -h), (h, -h, h)]),
        ((-1.0, 0.0, 0.0), [(-h, h, h), (-h, -h, h), (-h, -h, -h), (-h, h, -h)]),
        ((0.0, 1.0, 0.0), [(h, h, h), (-h, h, h), (-h, h, -h), (h, h, -h)]),
        ((0.0, -1.0, 0.0), [(h, -h, h), (h, -h, -h), (-h, -h, -h), (-h, -h, h)]),
        ((0.0, 0.0, 1.0), [(h, h, h), (-h, h, h), (-h, -h, h), (h, -h, h)]),
        ((0.0, 0.0, -1.0), [(h, h, -h), (h, -h, -h), (-h, -h, -h), (-h, h, -h)]),
    ]
    glBegin(GL_TRIANGLES)
    for nx, ny, nz, quad in faces:
        glNormal3f(float(nx), float(ny), float(nz))
        a, b, c, d = quad
        for vx, vy, vz in (a, b, c, a, c, d):
            glVertex3f(float(vx), float(vy), float(vz))
    glEnd()


class DexiaArm3DWidget(QOpenGLWidget):
    """Vue orbitale du modèle meshé (STL) selon les articulations."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        # Pas de vsync sur ce widget : réduit la latence perçue au trackpad / molette.
        _fmt = QSurfaceFormat.defaultFormat()
        _fmt.setSwapInterval(0)
        self.setFormat(_fmt)
        self._model: Optional[DexiaUrdfArmModel] = None
        self._bbox = np.array([[-0.3, -0.3, -0.1], [0.3, 0.3, 0.6]], dtype=float)
        self._center = np.array([0.0, 0.0, 0.25])
        self._dist = 1.2
        self._az = _DEFAULT_CAM_AZ_DEG
        self._el = _DEFAULT_CAM_EL_DEG
        self._last_pos: Optional[QPoint] = None
        self._drag_btn = Qt.MouseButton.NoButton
        self._j = [0.0] * 6 + [0.0]
        self._mesh_draw: list[Optional[Tuple[np.ndarray, np.ndarray, int]]] = []
        self._floor_y = 0.0
        self._grid_half = 0.8
        # Rayon caractéristique du modèle (m) pour cadrage caméra et limite de zoom.
        self._cam_fit_radius = 0.45
        self._dist_fit = 1.5
        self._az_fit = _DEFAULT_CAM_AZ_DEG
        self._el_fit = _DEFAULT_CAM_EL_DEG
        self.setMinimumSize(320, 240)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus | Qt.FocusPolicy.WheelFocus)
        self._scene_objs: list[dict[str, Any]] = []
        self._glu_quad: Any = None

    def add_simulation_object(self, spec: dict[str, Any]) -> None:
        """Ajoute une primitive à la scène (repère monde OpenGL, y vers le haut)."""
        if not _GL_OK:
            return
        self._scene_objs.append(clamp_simulation_object_for_gripper(dict(spec)))
        if len(self._scene_objs) > 80:
            self._scene_objs = self._scene_objs[-64:]
        self.update()

    def _framing_visual_indices(self) -> list[int]:
        """Indices de visuals utilisés pour le cadrage caméra (bras COMPLET)."""
        if self._model is None:
            return []
        # Cadrage sur le bras complet : base + tous les liens + pince.
        # base_link contient la base fixe ET les jambes de support -> doit être inclus.
        preferred_links = {
            "base_link",
            "link_1",
            "link_2",
            "link_3",
            "link_4",
            "link_5",
            "link_6",
            "gripper_left",
            "gripper_right",
            "grasp_frame",
        }
        preferred = [i for i, v in enumerate(self._model.visuals) if v.link_name in preferred_links]
        if preferred:
            return preferred
        return list(range(len(self._model.visuals)))

    def _render_visual_indices(self) -> list[int]:
        """Indices de visuals réellement affichés (bras COMPLET sans rien masquer)."""
        if self._model is None:
            return []
        # Afficher tous les liens : base_link contient Fixed_base + Support_Leg_1..5
        # qui font partie intégrante du bras visible (comme dans RViz/image 2).
        return list(range(len(self._model.visuals)))

    def load_urdf(self, path: str) -> bool:
        self._scene_objs.clear()
        if not path or not os.path.isfile(path):
            return False
        try:
            self._model = parse_urdf_arm(path)
        except Exception:
            self._model = None
            self._mesh_draw = []
            return False
        q0 = default_joint_map(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        Ts = self._model.link_poses(q0)
        mins = np.array([1e9, 1e9, 1e9], dtype=np.float64)
        maxs = np.array([-1e9, -1e9, -1e9], dtype=np.float64)
        framing_ids = set(self._framing_visual_indices())
        for vi, v in enumerate(self._model.visuals):
            if vi not in framing_ids:
                continue
            if v.vertices_tris.size == 0:
                continue
            Tl = Ts.get(v.link_name)
            if Tl is None:
                Tl = np.eye(4)
            T = Tl @ v.T_visual
            p = v.vertices_tris.reshape(-1, 3).astype(np.float64)
            ph = np.concatenate([p, np.ones((p.shape[0], 1), dtype=np.float64)], axis=1)
            w = (_B_URDF_TO_GL @ T @ ph.T).T[:, :3]
            mins = np.minimum(mins, w.min(axis=0))
            maxs = np.maximum(maxs, w.max(axis=0))
        if maxs[0] < mins[0] + 1e-6:
            mins = np.array([-0.3, -0.3, -0.1], dtype=np.float64)
            maxs = np.array([0.3, 0.3, 0.6], dtype=np.float64)
        self._bbox = np.stack([mins, maxs])
        self._center = (mins + maxs) / 2.0
        # Forcer le centre un peu plus haut pour bien voir le bras
        self._center[1] = max(self._center[1], 0.20)
        diag = float(np.linalg.norm(maxs - mins))
        self._cam_fit_radius = max(diag, 0.50)
        self._dist = _default_orbit_distance(self._cam_fit_radius)
        self._floor_y = float(mins[1]) - 0.01
        self._grid_half = max(diag * 4.0, 3.0)  # Grille plus grande comme RViz
        self._az = float(_DEFAULT_CAM_AZ_DEG)
        self._el = float(_DEFAULT_CAM_EL_DEG)
        self._mesh_draw = []
        for v in self._model.visuals:
            if v.vertices_tris.size == 0:
                self._mesh_draw.append(None)
            else:
                self._mesh_draw.append(_flat_mesh_from_tris(v.vertices_tris))
        self._dist_fit = float(self._dist)
        self._az_fit = float(self._az)
        self._el_fit = float(self._el)
        self.update()
        return True

    def set_joint_state(self, joints7: list[float]) -> None:
        if len(joints7) >= 7:
            new_j = [float(x) for x in joints7[:7]]
        elif len(joints7) == 6:
            new_j = [float(x) for x in joints7] + [0.0]
        else:
            return
        if len(self._j) == len(new_j) and all(abs(a - b) < 1e-4 for a, b in zip(self._j, new_j)):
            return
        self._j = new_j
        self.update()

    def fit_to_current_pose(self) -> None:
        """Recadre la caméra (utilisé manuellement, pas automatiquement)."""
        if self._model is None:
            return
        # Revenir simplement à la distance initiale de chargement : simple et sûr.
        self._dist = float(self._dist_fit)
        self._az = float(self._az_fit)
        self._el = float(self._el_fit)
        self._apply_dist_clamp()
        self.update()

    def initializeGL(self) -> None:  # noqa: N802
        if not _GL_OK:
            return
        # Fond studio teinté bleu DeXia (cohérent avec #272767).
        glClearColor(0.07, 0.07, 0.12, 1.0)
        glEnable(GL_DEPTH_TEST)
        try:
            glEnable(GL_MULTISAMPLE)
        except Exception:
            pass
        glEnable(GL_NORMALIZE)
        glShadeModel(GL_SMOOTH)
        # Ambiant global modéré : sinon tout paraît plat gris (effet « bruité »).
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, [0.09, 0.10, 0.16, 1.0])
        try:
            glLightModeli(GL_LIGHT_MODEL_LOCAL_VIEWER, GL_TRUE)
        except Exception:
            pass
        glEnable(GL_LIGHTING)
        glEnable(GL_LIGHT0)
        glEnable(GL_LIGHT1)
        # Key light (haut-avant-droite)
        glLightfv(GL_LIGHT0, GL_POSITION, [0.55, 0.85, 0.45, 0.0])
        glLightfv(GL_LIGHT0, GL_AMBIENT, [0.0, 0.0, 0.0, 1.0])
        glLightfv(GL_LIGHT0, GL_DIFFUSE, [0.92, 0.93, 0.96, 1.0])
        glLightfv(GL_LIGHT0, GL_SPECULAR, [0.95, 0.95, 0.98, 1.0])
        # Fill / contre-jour (gauche-arrière, bleuté)
        glLightfv(GL_LIGHT1, GL_POSITION, [-0.75, 0.45, -0.55, 0.0])
        glLightfv(GL_LIGHT1, GL_AMBIENT, [0.0, 0.0, 0.0, 1.0])
        glLightfv(GL_LIGHT1, GL_DIFFUSE, [0.22, 0.26, 0.34, 1.0])
        glLightfv(GL_LIGHT1, GL_SPECULAR, [0.35, 0.38, 0.45, 1.0])

        if _GLU_PRIMS_OK and gluNewQuadric is not None and gluQuadricNormals is not None:
            try:
                self._glu_quad = gluNewQuadric()
                gluQuadricNormals(self._glu_quad, GLU_SMOOTH)
            except Exception:
                self._glu_quad = None
        else:
            self._glu_quad = None

    def resizeGL(self, w: int, h: int) -> None:  # noqa: N802
        if not _GL_OK or h <= 0:
            return
        glViewport(0, 0, w, h)
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(_PERSP_FOV_Y_DEG, w / float(h), 0.02, 200.0)
        glMatrixMode(GL_MODELVIEW)

    def paintGL(self) -> None:  # noqa: N802
        if not _GL_OK:
            return
        self.makeCurrent()
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        az = np.radians(self._az)
        el = np.radians(self._el)
        eye = self._center + np.array(
            [
                self._dist * np.cos(el) * np.sin(az),
                self._dist * np.sin(el),
                self._dist * np.cos(el) * np.cos(az),
            ],
            dtype=np.float64,
        )
        up_w = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        V = _look_at_world_to_eye(eye, self._center, up_w)
        glLoadMatrixf(_mat_col_major_f(V.astype(np.float32)))

        if self._model is None:
            return

        cx, _, cz = float(self._center[0]), float(self._center[1]), float(self._center[2])
        _draw_floor_grid_and_axes(V, cx, self._floor_y, cz, self._grid_half)
        self._draw_scene_objects(V)

        qmap = default_joint_map(
            self._j[0],
            self._j[1],
            self._j[2],
            self._j[3],
            self._j[4],
            self._j[5],
            self._j[6],
        )
        Ts = self._model.link_poses(qmap)

        glEnable(GL_LIGHTING)
        client_on = False
        render_ids = set(self._render_visual_indices())
        for mi, (vis, mesh) in enumerate(zip(self._model.visuals, self._mesh_draw)):
            if mi not in render_ids:
                continue
            if mesh is None:
                continue
            verts, norms, count = mesh
            if count == 0:
                continue
            Tl = Ts.get(vis.link_name)
            if Tl is None:
                Tl = np.eye(4)
            T = Tl @ vis.T_visual
            MV = V @ _B_URDF_TO_GL @ T
            glLoadMatrixf(_mat_col_major_f(MV.astype(np.float32)))
            amb_diff, spec, shin = _palette_material(mi)
            glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, amb_diff)
            glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, spec)
            glMaterialfv(GL_FRONT_AND_BACK, GL_SHININESS, [shin])
            glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, [0.0, 0.0, 0.0, 1.0])
            if not client_on:
                glEnableClientState(GL_VERTEX_ARRAY)
                glEnableClientState(GL_NORMAL_ARRAY)
                client_on = True
            _set_vertex_normal_pointers(verts, norms)
            glDrawArrays(GL_TRIANGLES, 0, count)
        if client_on:
            glDisableClientState(GL_VERTEX_ARRAY)
            glDisableClientState(GL_NORMAL_ARRAY)

    def _draw_scene_objects(self, V: np.ndarray) -> None:
        if not self._scene_objs or not _GL_OK:
            return
        Vf = _mat_col_major_f(V.astype(np.float32))
        glEnable(GL_LIGHTING)
        q = self._glu_quad
        for obj in self._scene_objs:
            kind = str(obj.get("kind", "sphere")).lower()
            cen = obj.get("center", [0.28, 0.1, 0.15])
            cx, cy, cz = float(cen[0]), float(cen[1]), float(cen[2])
            rgb = obj.get("rgb", [0.65, 0.65, 0.7])
            rr, gg, bb = float(rgb[0]), float(rgb[1]), float(rgb[2])
            amb = [rr * 0.95, gg * 0.95, bb * 0.95, 1.0]
            glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, amb)
            glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR, [0.42, 0.42, 0.46, 1.0])
            glMaterialfv(GL_FRONT_AND_BACK, GL_SHININESS, [38.0])
            glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION, [0.0, 0.0, 0.0, 1.0])
            glLoadMatrixf(Vf)
            glPushMatrix()
            glTranslatef(cx, cy, cz)
            if kind == "box":
                hs = max(0.005, float(obj.get("half", obj.get("size", 0.05))))
                _draw_solid_cube(hs)
            elif kind == "sphere" and q is not None and gluSphere is not None:
                rad = max(0.005, float(obj.get("radius", 0.05)))
                gluSphere(q, rad, 22, 16)
            elif kind == "cylinder" and q is not None and gluCylinder is not None:
                radius = max(0.005, float(obj.get("radius", 0.04)))
                height = max(0.01, float(obj.get("height", 0.1)))
                glRotatef(-90.0, 1.0, 0.0, 0.0)
                glTranslatef(0.0, 0.0, -height * 0.5)
                gluCylinder(q, radius, radius, height, 20, 1)
            else:
                _draw_solid_cube(0.0095)
            glPopMatrix()

    def closeEvent(self, event) -> None:  # noqa: N802
        try:
            if self._glu_quad is not None and gluDeleteQuadric is not None:
                gluDeleteQuadric(self._glu_quad)
        except Exception:
            pass
        self._glu_quad = None
        super().closeEvent(event)

    def keyPressEvent(self, event) -> None:  # noqa: N802
        k = event.key()
        # Pavé num. : souvent le même Key_Plus / Key_Minus avec KeypadModifier.
        if k in (
            Qt.Key.Key_Plus,
            Qt.Key.Key_Equal,
        ):
            self.zoom_in()
            event.accept()
            return
        if k in (
            Qt.Key.Key_Minus,
            Qt.Key.Key_Underscore,
        ):
            self.zoom_out()
            event.accept()
            return
        # Touches de vue rapide :
        # T = vue du dessus (top) | F = vue de face | S = vue de côté
        if k == Qt.Key.Key_T:
            # Vue de haut en bas (plongeante)
            self._az = 25.0
            self._el = 75.0
            self._apply_dist_clamp()
            self.repaint()
            event.accept()
            return
        if k == Qt.Key.Key_B:
            # Vue de bas en haut
            self._az = 25.0
            self._el = -45.0
            self._apply_dist_clamp()
            self.repaint()
            event.accept()
            return
        if k == Qt.Key.Key_F:
            # Vue de face
            self._az = 0.0
            self._el = 15.0
            self._apply_dist_clamp()
            self.repaint()
            event.accept()
            return
        if k == Qt.Key.Key_S:
            # Vue de côté
            self._az = 90.0
            self._el = 15.0
            self._apply_dist_clamp()
            self.repaint()
            event.accept()
            return
        super().keyPressEvent(event)

    def enterEvent(self, event) -> None:  # noqa: N802
        # Molette / trackpad sans clic préalable sur le widget.
        self.setFocus(Qt.FocusReason.OtherFocusReason)
        super().enterEvent(event)

    def mousePressEvent(self, event) -> None:  # noqa: N802
        self.setFocus(Qt.FocusReason.MouseFocusReason)
        self._last_pos = QPoint(event.position().toPoint())
        self._drag_btn = event.button()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        self._drag_btn = Qt.MouseButton.NoButton
        self._last_pos = None

    def _orbit_pan_basis(self) -> tuple[np.ndarray, np.ndarray]:
        """Repère tangential au sol : `right`, `up_pan` (vertical écran) pour le pan."""
        az = np.radians(self._az)
        el = np.radians(self._el)
        to_eye = np.array(
            [
                np.cos(el) * np.sin(az),
                np.sin(el),
                np.cos(el) * np.cos(az),
            ],
            dtype=np.float64,
        )
        to_eye /= max(float(np.linalg.norm(to_eye)), 1e-12)
        up_w = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        fwd = -to_eye
        right = np.cross(fwd, up_w)
        rn = float(np.linalg.norm(right))
        if rn < 1e-8:
            right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        else:
            right /= rn
        up_pan = np.cross(right, fwd)
        up_pan /= max(float(np.linalg.norm(up_pan)), 1e-12)
        return right, up_pan

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._last_pos is None:
            return
        p = QPoint(event.position().toPoint())
        d = p - self._last_pos
        self._last_pos = p
        if self._drag_btn == Qt.MouseButton.LeftButton:
            self._az += d.x() * 0.42
            self._el = max(-89.0, min(89.0, self._el + d.y() * 0.42))
            self.repaint()
            return
        if self._drag_btn == Qt.MouseButton.RightButton:
            right, up_pan = self._orbit_pan_basis()
            sens = self._dist * 0.0020
            self._center += (-d.x() * sens * right + d.y() * sens * up_pan)
            self.repaint()

    def _dist_clamp_limits(self) -> tuple[float, float]:
        d = float(self._cam_fit_radius)
        d_min = max(d * 0.07, 0.06)
        d_max = max(d * 14.0, 20.0)
        return d_min, d_max

    def _apply_dist_clamp(self) -> None:
        lo, hi = self._dist_clamp_limits()
        self._dist = float(np.clip(self._dist, lo, hi))

    def zoom_in(self) -> None:
        """Rapproche la caméra (équivalent molette vers le haut)."""
        self._dist *= math.exp(-_ZOOM_STEP_PER_NOTCH)
        self._apply_dist_clamp()
        self.repaint()

    def zoom_out(self) -> None:
        """Éloigne la caméra (équivalent molette vers le bas)."""
        self._dist *= math.exp(_ZOOM_STEP_PER_NOTCH)
        self._apply_dist_clamp()
        self.repaint()

    def reset_camera_fit(self) -> None:
        """Recadre tout le bras : revient à la distance et angles du chargement initial."""
        self._dist = float(self._dist_fit)
        self._az = float(self._az_fit)
        self._el = float(self._el_fit)
        self._apply_dist_clamp()
        self.repaint()

    def wheelEvent(self, event) -> None:  # noqa: N802
        self.setFocus(Qt.FocusReason.MouseFocusReason)
        pd = event.pixelDelta()
        if pd.x() != 0 or pd.y() != 0:
            u = float(pd.y()) / _ZOOM_PIXELS_PER_NOTCH
        else:
            u = float(event.angleDelta().y()) / 120.0
        self._dist *= math.exp(-_ZOOM_STEP_PER_NOTCH * u)
        self._apply_dist_clamp()
        self.repaint()
        event.accept()


def opengl_available() -> bool:
    return _GL_OK
