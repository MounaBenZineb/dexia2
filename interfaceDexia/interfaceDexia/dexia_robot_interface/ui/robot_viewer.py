"""Colonne droite MONITOR : vue 3D locale (OpenGL, sans RViz), télémétrie, SAUVEGARDER."""

from __future__ import annotations

import os
from typing import Optional

from PySide6.QtCore import QPointF, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSlider,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.robot.kinematics import (
    end_effector_pose_from_resolved_urdf,
    rotation_matrix_to_rpy,
    simple_6dof_forward_kinematics,
)
from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path
from dexia_robot_interface.ui.arm_gl_viewer import DexiaArm3DWidget, opengl_available
from dexia_robot_interface.ui.theme import dexia_logo_pixmap


class AxesTriadWidget(QWidget):
    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(100, 100)
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0

    def set_orientation_rpy(self, roll: float, pitch: float, yaw: float) -> None:
        self._roll = roll
        self._pitch = pitch
        self._yaw = yaw
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        import math

        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.fillRect(self.rect(), QColor(15, 17, 22))

        cx = self.width() / 2
        cy = self.height() / 2
        scale = min(self.width(), self.height()) * 0.32

        cyaw, syaw = math.cos(self._yaw), math.sin(self._yaw)
        cp, sp = math.cos(self._pitch), math.sin(self._pitch)
        cr, sr = math.cos(self._roll), math.sin(self._roll)

        def rot(x: float, y: float, z: float) -> tuple[float, float]:
            x1 = cyaw * x - syaw * y
            y1 = syaw * x + cyaw * y
            z1 = z
            x2 = cp * x1 + sp * z1
            y2 = y1
            z2 = -sp * x1 + cp * z1
            xf = x2
            yf = cr * y2 - sr * z2
            return xf, yf

        axes = [
            (QColor(230, 70, 70), rot(1, 0, 0)),
            (QColor(70, 200, 100), rot(0, 1, 0)),
            (QColor(80, 140, 255), rot(0, 0, 1)),
        ]
        for color, (vx, vy) in axes:
            pen = QPen(color, 2.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            painter.setPen(pen)
            painter.drawLine(
                QPointF(cx, cy),
                QPointF(cx + vx * scale, cy - vy * scale),
            )
        painter.setPen(QColor(200, 200, 200))
        painter.drawText(6, 14, "X   Y   Z")


class RobotViewerPanel(QFrame):
    reset_estop_clicked = Signal()
    save_pose_clicked = Signal()
    learning_mode_toggled = Signal(bool)
    speed_changed = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("RobotViewerPanel")
        self._arm3d: Optional[DexiaArm3DWidget] = None
        self._arm_active = False
        self._pending_pose_fit = False
        # Le monitor doit rester dominant, même en fenêtre réduite.
        self._idle_viewport_min_height = 460
        self._active_viewport_min_height = 620
        self._idle_host_min_height = 320
        self._active_host_min_height = 480
        self._telem_joint_name_labels: list[QLabel] = []
        self._build()

    def _build(self) -> None:
        layout = QVBoxLayout(self)
        layout.setContentsMargins(2, 2, 2, 2)
        layout.setSpacing(2)

        brand_row = QHBoxLayout()
        brand_row.setSpacing(6)
        _bpix = dexia_logo_pixmap(32)
        if _bpix is not None:
            _bl = QLabel()
            _bl.setPixmap(_bpix)
            brand_row.addWidget(_bl)
        _bt = QLabel("MONITOR")
        _bt.setStyleSheet("color: #272767; font-weight: 800; font-size: 10px; letter-spacing: 1.6px;")
        brand_row.addWidget(_bt)
        brand_row.addStretch(1)
        layout.addLayout(brand_row)

        self._conn_strip = QFrame()
        self._conn_strip.setObjectName("ViewerConnectionStrip")
        self._conn_strip.setVisible(False)
        csl = QHBoxLayout(self._conn_strip)
        csl.setContentsMargins(12, 8, 12, 8)
        self._lbl_conn_strip = QLabel()
        self._lbl_conn_strip.setObjectName("ViewerConnectionStripText")
        self._lbl_conn_strip.setWordWrap(True)
        csl.addWidget(self._lbl_conn_strip, 1)
        layout.addWidget(self._conn_strip)

        viewer_card = QFrame()
        viewer_card.setObjectName("ViewerCard")
        viewer_layout = QVBoxLayout(viewer_card)
        viewer_layout.setContentsMargins(0, 0, 0, 0)
        viewer_layout.setSpacing(2)

        tabs = QTabWidget()
        tabs.setObjectName("ViewerTabs")

        view3d = QWidget()
        v3 = QVBoxLayout(view3d)
        v3.setContentsMargins(0, 0, 0, 0)
        v3.setSpacing(2)

        self._viewport = QFrame()
        self._viewport.setObjectName("RvizViewport")
        self._viewport.setMinimumHeight(self._idle_viewport_min_height)
        vp = QVBoxLayout(self._viewport)
        vp.setContentsMargins(2, 2, 2, 2)
        vp.setSpacing(2)

        self._warn_calib = QLabel("Calibration requise")
        self._warn_calib.setObjectName("CalibBanner")
        self._warn_calib.setAlignment(Qt.AlignmentFlag.AlignCenter)
        vp.addWidget(self._warn_calib)

        self._arm_host = QFrame()
        self._arm_host.setObjectName("Arm3DHost")
        self._arm_host.setMinimumHeight(self._idle_host_min_height)
        self._arm_host_layout = QVBoxLayout(self._arm_host)
        self._arm_host_layout.setContentsMargins(0, 0, 0, 0)
        self._arm_host_layout.setSpacing(0)

        self._arm_label = QLabel(
            "Vue 3D — chargez le modèle du bras (URDF + meshes STL).\n"
            "Aucun processus RViz : rendu OpenGL intégré.\n"
            "Axes : X rouge · Y vert · Z bleu"
        )
        self._arm_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._arm_label.setWordWrap(True)
        self._arm_host_layout.addWidget(self._arm_label, 1)
        vp.addWidget(self._arm_host, 1)

        arm_row = QHBoxLayout()
        arm_row.setSpacing(8)
        self._btn_arm = QPushButton("Lancer bras (modèle 3D)")
        self._btn_arm.setObjectName("ViewerActionBtn")
        self._btn_stop_arm = QPushButton("Arrêter la vue 3D")
        self._btn_stop_arm.setObjectName("ViewerActionBtn")
        self._btn_arm.clicked.connect(self._on_launch_arm_model)
        self._btn_stop_arm.clicked.connect(self._on_stop_arm_model)
        arm_row.addWidget(self._btn_arm)
        arm_row.addWidget(self._btn_stop_arm)
        vp.addLayout(arm_row)

        zoom_row = QHBoxLayout()
        zoom_row.setSpacing(8)
        self._btn_zoom_in = QPushButton("Zoom +")
        self._btn_zoom_in.setObjectName("ViewerZoomBtn")
        self._btn_zoom_in.setToolTip("Rapprocher la vue (zoom avant)")
        self._btn_zoom_out = QPushButton("Zoom −")
        self._btn_zoom_out.setObjectName("ViewerZoomBtn")
        self._btn_zoom_out.setToolTip("Éloigner la vue (zoom arrière)")
        self._btn_fit_view = QPushButton("Tout voir")
        self._btn_fit_view.setObjectName("ViewerZoomBtn")
        self._btn_fit_view.setToolTip("Afficher tout le modèle (recadrage initial)")
        self._btn_zoom_in.clicked.connect(self._on_arm_zoom_in)
        self._btn_zoom_out.clicked.connect(self._on_arm_zoom_out)
        self._btn_fit_view.clicked.connect(self._on_arm_fit_view)
        for b in (self._btn_zoom_in, self._btn_zoom_out, self._btn_fit_view):
            b.setEnabled(False)
            b.setVisible(False)

        v3.addWidget(self._viewport, 1)

        toggles = QHBoxLayout()
        toggles.setSpacing(12)
        self._chk_pco = QCheckBox("PCO")
        self._chk_base = QCheckBox("Base link")
        toggles.addWidget(self._chk_pco)
        toggles.addWidget(self._chk_base)
        toggles.addStretch(1)
        leg = QLabel("X rouge · Y vert · Z bleu")
        leg.setObjectName("AxisLegend")
        toggles.addWidget(leg)
        v3.addLayout(toggles)

        tabs.addTab(view3d, "Vue 3D")

        video = QWidget()
        vl = QVBoxLayout(video)
        vl.setContentsMargins(12, 12, 12, 12)
        vl.setSpacing(10)
        self._video_hint = QLabel("Flux vidéo — connectez une caméra / module vision.")
        self._video_hint.setWordWrap(True)
        self._video_hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        vl.addStretch(1)
        vl.addWidget(self._video_hint)
        vl.addStretch(1)
        tabs.addTab(video, "Flux Vidéo")

        viewer_layout.addWidget(tabs)

        ctrl_row = QHBoxLayout()
        ctrl_row.setSpacing(12)
        self._btn_learn = QPushButton("Mode apprentissage")
        self._btn_learn.setCheckable(True)
        self._btn_learn.setObjectName("LearnModeBtn")
        self._btn_learn.toggled.connect(self.learning_mode_toggled.emit)
        self._btn_stop = QPushButton("STOP")
        self._btn_stop.setObjectName("BigStopBtn")
        self._btn_stop.setMinimumHeight(48)
        self._btn_estop_reset = QPushButton("Reset E-Stop")
        self._btn_estop_reset.setObjectName("ViewerResetBtn")
        self._btn_estop_reset.clicked.connect(self.reset_estop_clicked.emit)
        ctrl_row.addWidget(self._btn_learn)
        ctrl_row.addStretch(1)
        ctrl_row.addWidget(self._btn_stop)
        ctrl_row.addWidget(self._btn_estop_reset)
        viewer_layout.addLayout(ctrl_row)

        layout.addWidget(viewer_card, 6)

        telem = QGroupBox("État du robot")
        telem.setObjectName("DexiaCard")
        tl = QGridLayout(telem)
        tl.setHorizontalSpacing(16)

        left_col = QVBoxLayout()
        left_col.addWidget(QLabel("Axes (rad / m)"))
        self._joint_labels = [QLabel("0.000") for _ in range(7)]
        self._telem_joint_name_labels.clear()
        for i, lab in enumerate(self._joint_labels):
            row = QHBoxLayout()
            name = f"J{i + 1}" if i < 6 else "Pince"
            nl = QLabel(name)
            self._telem_joint_name_labels.append(nl)
            row.addWidget(nl)
            row.addWidget(lab)
            left_col.addLayout(row)

        mid_col = QVBoxLayout()
        mid_col.addWidget(QLabel("Position (m)"))
        self._pos_labels = [QLabel("0.000") for _ in range(3)]
        for i, axis in enumerate(("x", "y", "z")):
            row = QHBoxLayout()
            row.addWidget(QLabel(axis))
            row.addWidget(self._pos_labels[i])
            mid_col.addLayout(row)

        right_col = QVBoxLayout()
        right_col.addWidget(QLabel("Orientation (rad)"))
        self._ori_labels = [QLabel("0.000") for _ in range(3)]
        for i, name in enumerate(("Roll", "Pitch", "Yaw")):
            row = QHBoxLayout()
            row.addWidget(QLabel(name))
            row.addWidget(self._ori_labels[i])
            right_col.addLayout(row)

        tl.addLayout(left_col, 0, 0)
        tl.addLayout(mid_col, 0, 1)
        tl.addLayout(right_col, 0, 2)

        mini = QHBoxLayout()
        self._axes = AxesTriadWidget()
        mini.addWidget(self._axes)
        mini.addStretch(1)
        tl.addLayout(mini, 1, 0, 1, 3)

        telem.setObjectName("RobotTelemetryCard")

        save_row = QHBoxLayout()
        save_row.setContentsMargins(0, 0, 0, 0)
        self._btn_save_pose = QPushButton("SAUVEGARDER")
        self._btn_save_pose.setObjectName("SavePoseBtn")
        self._btn_save_pose.setMinimumHeight(44)
        self._btn_save_pose.clicked.connect(self.save_pose_clicked.emit)
        save_row.addWidget(self._btn_save_pose, 1)
        bottom_panel = QWidget()
        bottom_layout = QVBoxLayout(bottom_panel)
        bottom_layout.setContentsMargins(0, 0, 0, 0)
        bottom_layout.setSpacing(2)
        bottom_layout.addWidget(telem)
        bottom_layout.addLayout(save_row)

        footer_card = QFrame()
        footer_card.setObjectName("ViewerFooterCard")
        footer_layout = QHBoxLayout(footer_card)
        footer_layout.setContentsMargins(0, 0, 0, 0)
        footer_layout.setSpacing(12)

        status = QHBoxLayout()
        self._lbl_ok = QLabel("Système : OK")
        self._lbl_traj = QLabel("Programme : —")
        self._lbl_estop = QLabel("E-Stop : inactif")
        status.addWidget(self._lbl_ok)
        status.addWidget(self._lbl_traj)
        status.addWidget(self._lbl_estop)
        status.addStretch(1)
        footer_layout.addLayout(status)

        speed_row = QHBoxLayout()
        speed_row.setSpacing(8)
        speed_row.addWidget(QLabel("Vitesse max. du bras"))
        self._speed = QSlider(Qt.Orientation.Horizontal)
        self._speed.setRange(0, 100)
        self._speed.setValue(100)
        self._speed.valueChanged.connect(self.speed_changed.emit)
        self._lbl_speed = QLabel("100 %")
        self._speed.valueChanged.connect(lambda v: self._lbl_speed.setText(f"{v} %"))
        speed_row.addWidget(self._speed, 1)
        speed_row.addWidget(self._lbl_speed)
        footer_layout.addLayout(speed_row)

        bottom_layout.addWidget(footer_card)

        # Le bas (état robot + footer) devient scrollable si la fenêtre est petite.
        bottom_scroll = QScrollArea()
        bottom_scroll.setObjectName("MonitorBottomScroll")
        bottom_scroll.setWidgetResizable(True)
        bottom_scroll.setFrameShape(QFrame.Shape.NoFrame)
        bottom_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        bottom_scroll.setWidget(bottom_panel)
        layout.addWidget(bottom_scroll, 1)
        self._apply_telem_joint_labels_from_urdf()

    def _apply_telem_joint_labels_from_urdf(self) -> None:
        """Même axes que RViz (parsing URDF)."""
        try:
            from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path
            from dexia_robot_interface.robot.urdf_scene import (
                get_revolute_joint_axes,
                joint_motion_tooltip_fr,
                urdf_axis_dominant_label,
            )
        except ImportError:
            return
        path = resolve_default_urdf_path()
        if not path or not os.path.isfile(path):
            return
        axes = get_revolute_joint_axes(path)
        for i in range(min(6, len(self._telem_joint_name_labels))):
            jn = f"joint_{i + 1}"
            ax = axes.get(jn)
            if ax is None:
                continue
            tag = urdf_axis_dominant_label(ax)
            w = self._telem_joint_name_labels[i]
            w.setText(f"J{i + 1}·{tag}")
            w.setToolTip(joint_motion_tooltip_fr(jn, ax))

    def _set_arm_focus_mode(self, active: bool) -> None:
        self._warn_calib.setVisible(not active)
        self._viewport.setMinimumHeight(
            self._active_viewport_min_height if active else self._idle_viewport_min_height
        )
        self._arm_host.setMinimumHeight(
            self._active_host_min_height if active else self._idle_host_min_height
        )
        self.updateGeometry()

    def _on_launch_arm_model(self) -> None:
        if self._arm_active and self._arm3d is not None:
            # Si la vue est déjà active, recadrer en "tout voir" pour retrouver le bras complet.
            self._arm3d.reset_camera_fit()
            return
        if not opengl_available():
            QMessageBox.warning(
                self,
                "OpenGL",
                "PyOpenGL n’est pas installé.\n\n"
                "Dans le dossier du projet (ou votre venv) :\n"
                "  python3 -m pip install PyOpenGL PyOpenGL_accelerate\n\n"
                "Ou : pip install -r requirements.txt",
            )
            return
        urdf = resolve_default_urdf_path()
        if not urdf or not os.path.isfile(urdf):
            QMessageBox.warning(
                self,
                "URDF",
                "Fichier URDF introuvable.\n"
                "Définissez DEXIA_URDF_PATH ou placez le workspace avec src/mon_robot_description.",
            )
            return
        self._arm_label.hide()
        if self._arm3d is None:
            self._arm3d = DexiaArm3DWidget(self._arm_host)
            self._arm_host_layout.addWidget(self._arm3d, 1)
        if not self._arm3d.load_urdf(urdf):
            self._arm_label.show()
            QMessageBox.warning(self, "Modèle 3D", "Impossible de charger l’URDF ou les meshes STL.")
            return
        # Cadrage initial garanti : afficher le bras complet au lancement.
        self._arm3d.reset_camera_fit()
        self._arm3d.show()
        self._arm3d.setFocus(Qt.FocusReason.OtherFocusReason)
        self._arm_active = True
        self._pending_pose_fit = True
        self._set_arm_focus_mode(True)
        self._arm_label.setText("Modèle 3D actif (OpenGL).")
        self._set_arm_zoom_buttons_enabled(True)

    def _set_arm_zoom_buttons_enabled(self, on: bool) -> None:
        self._btn_zoom_in.setEnabled(on)
        self._btn_zoom_out.setEnabled(on)
        self._btn_fit_view.setEnabled(on)

    def _on_arm_zoom_in(self) -> None:
        if self._arm3d is not None:
            self._arm3d.zoom_in()

    def _on_arm_zoom_out(self) -> None:
        if self._arm3d is not None:
            self._arm3d.zoom_out()

    def _on_arm_fit_view(self) -> None:
        if self._arm3d is not None:
            self._arm3d.reset_camera_fit()

    def _on_stop_arm_model(self) -> None:
        if self._arm3d is not None:
            self._arm_host_layout.removeWidget(self._arm3d)
            self._arm3d.deleteLater()
            self._arm3d = None
        self._arm_active = False
        self._pending_pose_fit = False
        self._arm_label.show()
        self._arm_label.setText(
            "Vue 3D — chargez le modèle du bras (URDF + meshes STL).\n"
            "Aucun processus RViz : rendu OpenGL intégré."
        )
        self._set_arm_zoom_buttons_enabled(False)
        self._set_arm_focus_mode(False)

    def update_arm_pose(self, joints7: list[float]) -> None:
        """Met à jour la pose du modèle (7 valeurs : 6 rad + pince en m)."""
        if self._arm3d is None or not self._arm_active:
            return
        if len(joints7) >= 7:
            self._arm3d.set_joint_state(joints7[:7])
        elif len(joints7) == 6:
            self._arm3d.set_joint_state(joints7 + [0.0])
        if self._pending_pose_fit:
            self._arm3d.fit_to_current_pose()
            self._pending_pose_fit = False

    def connect_stop_to(self, slot) -> None:
        self._btn_stop.clicked.connect(slot)

    def set_serial_connection(self, connected: bool, detail: str = "") -> None:
        self._conn_strip.setVisible(connected)
        if connected and detail:
            self._lbl_conn_strip.setText(
                f"●  Bras connecté — {detail} · télémétrie live · affichage synchronisé avec les consignes."
            )
        elif connected:
            self._lbl_conn_strip.setText(
                "●  Bras connecté · télémétrie live · affichage synchronisé avec les consignes."
            )
        else:
            self._lbl_conn_strip.clear()

    def set_joint_readouts(self, joints: list[float]) -> None:
        if len(joints) < 6:
            return
        for i in range(6):
            self._joint_labels[i].setText(f"{joints[i]: .4f}")
        if len(joints) >= 7:
            self._joint_labels[6].setText(f"{joints[6]: .5f}")

        arm6 = joints[:6]
        j7 = joints[6] if len(joints) >= 7 else 0.0
        ee = end_effector_pose_from_resolved_urdf(list(arm6) + [j7])
        if ee is not None:
            pos, R = ee
        else:
            pos, R = simple_6dof_forward_kinematics(arm6)
        roll, pitch, yaw = rotation_matrix_to_rpy(R)
        for i, v in enumerate(pos.tolist()):
            self._pos_labels[i].setText(f"{v: .4f}")
        self._ori_labels[0].setText(f"{roll: .4f}")
        self._ori_labels[1].setText(f"{pitch: .4f}")
        self._ori_labels[2].setText(f"{yaw: .4f}")
        self._axes.set_orientation_rpy(roll, pitch, yaw)
        self.update_arm_pose(joints)

    def set_robot_ok(self, ok: bool) -> None:
        self._lbl_ok.setText("Système : OK" if ok else "Système : défaut")
        self._lbl_ok.setStyleSheet("color: #2e7d32;" if ok else "color: #c62828;")

    def set_estop_active(self, active: bool) -> None:
        self._lbl_estop.setText("E-Stop : ACTIF" if active else "E-Stop : inactif")
        self._lbl_estop.setStyleSheet("color: #c62828; font-weight: 600;" if active else "")

    def set_trajectory_state(self, text: str) -> None:
        self._lbl_traj.setText(f"Programme : {text}")

    def speed_percent(self) -> int:
        return int(self._speed.value())

    def set_learning_ui(self, on: bool) -> None:
        self._btn_learn.blockSignals(True)
        self._btn_learn.setChecked(on)
        self._btn_learn.blockSignals(False)
