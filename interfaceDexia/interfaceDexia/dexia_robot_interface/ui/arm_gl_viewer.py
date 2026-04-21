"""Affichage 3D du bras depuis l’URDF (OpenGL local, sans RViz)."""

from __future__ import annotations

import ctypes
import math
import os
from typing import Optional, Tuple

import numpy as np
from PySide6.QtCore import QPoint, Qt
from PySide6.QtOpenGLWidgets import QOpenGLWidget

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
        GL_FRONT_AND_BACK,
        GL_LIGHT0,
        GL_LIGHT1,
        GL_LIGHTING,
        GL_LIGHT_MODEL_AMBIENT,
        GL_LIGHT_MODEL_LOCAL_VIEWER,
        GL_LINES,
        GL_MODELVIEW,
        GL_MODELVIEW_MATRIX,
        GL_MULTISAMPLE,
        GL_NICEST,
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
        glGetFloatv,
        glMaterialfv,
        glMatrixMode,
        glShadeModel,
        glVertex3f,
        glViewport,
    )
    from OpenGL.GLU import gluLookAt, gluPerspective  # type: ignore
    from OpenGL.raw.GL.VERSION.GL_1_1 import (  # type: ignore
        glNormalPointer as _glNormalPointer_raw,
        glVertexPointer as _glVertexPointer_raw,
    )

    _GL_OK = True
except ImportError:
    _GL_OK = False
    _glVertexPointer_raw = None  # type: ignore[misc, assignment]
    _glNormalPointer_raw = None  # type: ignore[misc, assignment]


def _mat_col_major_f(M: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(M.T, dtype=np.float32).ravel()


# URDF (REP-103 : z « haut ») → OpenGL (y « haut » pour gluLookAt / grille au sol).
# FOV vertical utilisé dans resizeGL (gluPerspective), doit rester cohérent avec _fit_camera_distance.
_PERSP_FOV_Y_DEG = 42.0
# Vue par défaut : profil 3/4 (comme RViz) — bras visible de la base à la pince.
# Az=45° (diagonale avant-gauche) + El=22° (légèrement surelevée, pas de haut).
_DEFAULT_CAM_AZ_DEG = 45.0
_DEFAULT_CAM_EL_DEG = 22.0


def _fit_camera_distance(bbox_diag: float) -> float:
    """
    Distance de sécurité pour voir tout le bras (0.75m diag).
    Garantit au moins 6 mètres pour éviter l'effet 'zoomé dans la base'.
    """
    d = float(max(bbox_diag, 0.40))
    return max(d * 10.0, 6.0)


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
    """Couleur blanche demandée par l'utilisateur."""
    amb_diff = [0.95, 0.95, 0.95, 1.0]
    spec = [0.1, 0.1, 0.1, 1.0]
    shininess = 16.0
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
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST)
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


class DexiaArm3DWidget(QOpenGLWidget):
    """Vue orbitale du modèle meshé (STL) selon les articulations."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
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
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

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

    def _focus_center_from_chain(self, Ts: dict[str, np.ndarray]) -> Optional[np.ndarray]:
        """Centre visé par caméra : milieu du bras complet (base → pince)."""
        if self._model is None:
            return None
        # Viser le milieu de la chaîne pour voir tout le bras (base + bras + pince)
        focus_links = (
            "base_link",
            "link_1",
            "link_2",
            "link_3",
            "link_4",
            "link_5",
            "link_6",
        )
        pts: list[np.ndarray] = []
        for ln in focus_links:
            T = Ts.get(ln)
            if T is None:
                continue
            p = (_B_URDF_TO_GL @ np.array([T[0, 3], T[1, 3], T[2, 3], 1.0], dtype=np.float64))[:3]
            pts.append(np.asarray(p, dtype=np.float64))
        if not pts:
            return None

    def load_urdf(self, path: str) -> bool:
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
        has_pts = False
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
            has_pts = True
        self._bbox = np.stack([mins, maxs])
        self._center = (mins + maxs) / 2.0
        # Forcer le centre un peu plus haut pour bien voir le bras
        self._center[1] = max(self._center[1], 0.20)
        diag = float(np.linalg.norm(maxs - mins))
        self._cam_fit_radius = max(diag, 0.50)
        self._dist = _fit_camera_distance(self._cam_fit_radius)
        print(f"[DEBUG VIEWER] load_urdf has_pts={has_pts}")
        print(f"[DEBUG VIEWER] load_urdf mins={mins} maxs={maxs}")
        print(f"[DEBUG VIEWER] load_urdf center={self._center} diag={diag}")
        print(f"[DEBUG VIEWER] load_urdf cam_fit_radius={self._cam_fit_radius} dist={self._dist}")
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
        # Fond type « studio » sombre (proche Niryo / RViz sombre).
        glClearColor(0.06, 0.07, 0.09, 1.0)
        glEnable(GL_DEPTH_TEST)
        try:
            glEnable(GL_MULTISAMPLE)
        except Exception:
            pass
        glEnable(GL_NORMALIZE)
        glShadeModel(GL_SMOOTH)
        # Ambiant global modéré : sinon tout paraît plat gris (effet « bruité »).
        glLightModelfv(GL_LIGHT_MODEL_AMBIENT, [0.10, 0.11, 0.13, 1.0])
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
            ]
        )
        gluLookAt(
            float(eye[0]),
            float(eye[1]),
            float(eye[2]),
            float(self._center[0]),
            float(self._center[1]),
            float(self._center[2]),
            0.0,
            1.0,
            0.0,
        )

        if self._model is None:
            return

        # Une seule lecture de la vue : évite glPushMatrix × N (pile ~32 → overflow avec 36+ meshes).
        view_flat = glGetFloatv(GL_MODELVIEW_MATRIX)
        # PyOpenGL retourne les 16 floats dans numpy avec une disposition mémoire 
        # (les colonnes deviennent les lignes du tableau numpy). 
        # On doit utiliser .T pour récupérer une vraie matrice 4x4 mathématique [R | t]
        V = np.asarray(view_flat, dtype=np.float64).T


        cx, _, cz = float(self._center[0]), float(self._center[1]), float(self._center[2])
        _draw_floor_grid_and_axes(V, cx, self._floor_y, cz, self._grid_half)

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
            self.update()
            event.accept()
            return
        if k == Qt.Key.Key_B:
            # Vue de bas en haut
            self._az = 25.0
            self._el = -45.0
            self._apply_dist_clamp()
            self.update()
            event.accept()
            return
        if k == Qt.Key.Key_F:
            # Vue de face
            self._az = 0.0
            self._el = 15.0
            self._apply_dist_clamp()
            self.update()
            event.accept()
            return
        if k == Qt.Key.Key_S:
            # Vue de côté
            self._az = 90.0
            self._el = 15.0
            self._apply_dist_clamp()
            self.update()
            event.accept()
            return
        super().keyPressEvent(event)

    def mousePressEvent(self, event) -> None:  # noqa: N802
        self.setFocus(Qt.FocusReason.MouseFocusReason)
        self._last_pos = QPoint(event.position().toPoint())
        self._drag_btn = event.button()

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        self._drag_btn = Qt.MouseButton.NoButton
        self._last_pos = None

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        if self._last_pos is None or self._drag_btn != Qt.MouseButton.LeftButton:
            return
        p = QPoint(event.position().toPoint())
        d = p - self._last_pos
        self._last_pos = p
        self._az += d.x() * 0.35
        self._el = max(-89.0, min(89.0, self._el + d.y() * 0.35))
        self.update()

    def _dist_clamp_limits(self) -> tuple[float, float]:
        d = float(self._cam_fit_radius)
        # Permettre un zoom avant et arrière beaucoup plus large
        d_min = max(d * 0.1, 0.05)
        d_max = max(d * 500.0, 500.0)
        return d_min, d_max

    def _apply_dist_clamp(self) -> None:
        lo, hi = self._dist_clamp_limits()
        self._dist = float(np.clip(self._dist, lo, hi))

    def zoom_in(self) -> None:
        """Rapproche la caméra (équivalent molette vers le haut)."""
        self._dist *= 0.92
        self._apply_dist_clamp()
        self.update()

    def zoom_out(self) -> None:
        """Éloigne la caméra (équivalent molette vers le bas)."""
        self._dist *= 1.09
        self._apply_dist_clamp()
        self.update()

    def reset_camera_fit(self) -> None:
        """Recadre tout le bras : revient à la distance et angles du chargement initial."""
        self._dist = float(self._dist_fit)
        self._az = float(self._az_fit)
        self._el = float(self._el_fit)
        self._apply_dist_clamp()
        self.update()

    def wheelEvent(self, event) -> None:  # noqa: N802
        dy = event.angleDelta().y()
        self._dist *= 0.92 if dy > 0 else 1.09
        self._apply_dist_clamp()
        self.update()


def opengl_available() -> bool:
    return _GL_OK
