"""Panneau commande bras — charte DEXIA + onglets type studio."""

from __future__ import annotations

import json
import math
from pathlib import Path

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QSpinBox,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.theme import dexia_logo_pixmap


class ControlPanel(QFrame):
    joints_changed = Signal(list)
    save_position_clicked = Signal()
    connect_serial_clicked = Signal(str, int)
    disconnect_serial_clicked = Signal()
    refresh_serial_ports_clicked = Signal()
    free_motion_toggled = Signal(bool)

    home_clicked = Signal()
    move_axes_clicked = Signal()
    cancel_clicked = Signal()
    capture_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ControlPanel")
        self._sliders: list[QSlider] = []
        self._spinners: list[QDoubleSpinBox] = []
        self._pill_labels: list[QLabel] = []
        self._speed_slider: QSlider | None = None
        self._speed_value_lbl: QLabel | None = None
        self._free_motion = False
        self._joint_row_labels: list[QLabel] = []
        self._build()

    def _fabri_black_btn(self, text: str) -> QPushButton:
        b = QPushButton(text)
        b.setObjectName("FabriBlackBtn")
        b.setMinimumHeight(40)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        return b

    def _fabri_outline_btn(self, text: str) -> QPushButton:
        b = QPushButton(text)
        b.setObjectName("FabriOutlineBtn")
        b.setMinimumHeight(38)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        return b

    def _refresh_pills(self) -> None:
        for i, sp in enumerate(self._spinners):
            if i >= len(self._pill_labels):
                break
            if i < 6:
                rad = sp.value()
                deg = math.degrees(rad)
                # Affichage centré sur 0° : [-180, 180], pas 270° pour -90°.
                deg_n = (deg + 180.0) % 360.0 - 180.0
                self._pill_labels[i].setText(f"{int(round(deg_n)):+04d}")
            else:
                mm = sp.value() * 1000.0
                self._pill_labels[i].setText(f"{mm:04.0f}")

    def _build(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(16)

        # —— Carte principale style FABRI ——
        arm = QFrame()
        arm.setObjectName("FabriArmSurface")
        arm_l = QVBoxLayout(arm)
        arm_l.setContentsMargins(20, 16, 20, 20)
        arm_l.setSpacing(12)

        head = QHBoxLayout()
        head.setSpacing(14)
        lp = dexia_logo_pixmap(42)
        if lp is not None:
            logo_lbl = QLabel()
            logo_lbl.setPixmap(lp)
            head.addWidget(logo_lbl)
        else:
            brand = QLabel("DEXIA")
            brand.setObjectName("FabriBrandTitle")
            head.addWidget(brand)
        sub = QLabel("ARM COMMAND")
        sub.setObjectName("FabriArmSubtitle")
        head.addWidget(sub)
        head.addStretch(1)
        arm_l.addLayout(head)
        kin_hint = QLabel(
            "Chaque joint tourne autour de son axe URDF (Z, X, Y…), comme dans RViz — "
            "les curseurs sont horizontaux mais les mouvements 3D ne sont pas tous « gauche/droite »."
        )
        kin_hint.setObjectName("FabriKinematicsHint")
        kin_hint.setWordWrap(True)
        kin_hint.setStyleSheet("color: #5a5f66; font-size: 11px;")
        arm_l.addWidget(kin_hint)

        tabs = QTabWidget()
        tabs.setObjectName("FabriTabs")

        axes_page = QWidget()
        ax_outer = QHBoxLayout(axes_page)
        ax_outer.setSpacing(20)

        # Colonne gauche : SAVE, PLAY, STOP
        col_l = QVBoxLayout()
        col_l.setSpacing(10)
        self._btn_save = self._fabri_black_btn("SAVE")
        self._btn_play = self._fabri_black_btn("PLAY")
        self._btn_stop = self._fabri_black_btn("STOP")
        self._btn_save.clicked.connect(self.save_position_clicked.emit)
        self._btn_play.clicked.connect(self.move_axes_clicked.emit)
        self._btn_stop.clicked.connect(self.cancel_clicked.emit)
        col_l.addWidget(self._btn_save)
        col_l.addWidget(self._btn_play)
        col_l.addWidget(self._btn_stop)
        col_l.addStretch(1)

        # Centre : curseurs + pilules
        center = QVBoxLayout()
        center.setSpacing(14)

        self._sliders.clear()
        self._spinners.clear()
        self._pill_labels.clear()
        self._joint_row_labels.clear()

        for i in range(7):
            sp = QDoubleSpinBox()
            if i < 6:
                sp.setRange(-6.2832, 6.2832)
                sp.setDecimals(4)
                sp.setSingleStep(0.01)
            else:
                sp.setRange(0.0, 0.02)
                sp.setDecimals(5)
                sp.setSingleStep(0.0005)
            sp.setVisible(False)

            sl = QSlider(Qt.Orientation.Horizontal)
            sl.setObjectName("FabriJointSlider")
            if i < 6:
                sl.setRange(-62832, 62832)
            else:
                sl.setRange(0, 20000)
            sl.setValue(0)
            sl.setMinimumHeight(28)

            pill = QLabel("000")
            pill.setObjectName("FabriValuePill")
            pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
            pill.setFixedWidth(52)
            pill.setMinimumHeight(32)

            row = QHBoxLayout()
            lab = QLabel(f"Joint {i + 1}" if i < 6 else "Gripper (m)")
            self._joint_row_labels.append(lab)
            lab.setObjectName("FabriJointLabel")
            lab.setMinimumWidth(72)
            row.addWidget(lab)
            row.addWidget(sl, 1)
            row.addWidget(pill)
            center.addLayout(row)

            def _mk_slider(idx: int):
                def _on_slider(v: int) -> None:
                    if idx < 6:
                        rad = v / 10000.0
                    else:
                        rad = v / 1000000.0
                    self._spinners[idx].blockSignals(True)
                    self._spinners[idx].setValue(rad)
                    self._spinners[idx].blockSignals(False)
                    self._refresh_pills()
                    self._emit_joints()

                return _on_slider

            def _mk_spin(idx: int):
                def _on_spin(_v: float) -> None:
                    rad = self._spinners[idx].value()
                    self._sliders[idx].blockSignals(True)
                    if idx < 6:
                        self._sliders[idx].setValue(int(round(rad * 10000)))
                    else:
                        self._sliders[idx].setValue(int(round(rad * 1000000)))
                    self._sliders[idx].blockSignals(False)
                    self._refresh_pills()
                    self._emit_joints()

                return _on_spin

            sl.valueChanged.connect(_mk_slider(i))
            sp.valueChanged.connect(_mk_spin(i))

            self._sliders.append(sl)
            self._spinners.append(sp)
            self._pill_labels.append(pill)

        # Vitesse (comme FABRI : dernière ligne + icône vitesse)
        speed_row = QHBoxLayout()
        spd_icon = QLabel("⏱")
        spd_icon.setObjectName("FabriJointLabel")
        spd_icon.setMinimumWidth(56)
        spd_icon.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._speed_slider = QSlider(Qt.Orientation.Horizontal)
        self._speed_slider.setObjectName("FabriJointSlider")
        self._speed_slider.setRange(1, 100)
        self._speed_slider.setValue(100)
        self._speed_slider.setMinimumHeight(28)
        self._speed_value_lbl = QLabel("100")
        self._speed_value_lbl.setObjectName("FabriValuePill")
        self._speed_value_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._speed_value_lbl.setFixedWidth(52)
        self._speed_value_lbl.setMinimumHeight(32)
        self._speed_slider.valueChanged.connect(
            lambda v: self._speed_value_lbl.setText(f"{v:03d}")
        )
        speed_row.addWidget(spd_icon)
        speed_row.addWidget(self._speed_slider, 1)
        speed_row.addWidget(self._speed_value_lbl)
        center.addLayout(speed_row)

        ax_outer.addLayout(col_l)
        ax_outer.addLayout(center, 1)

        # Colonne droite : EXPORT, IMPORT, RESET
        col_r = QVBoxLayout()
        col_r.setSpacing(10)
        self._btn_export = self._fabri_black_btn("EXPORT")
        self._btn_import = self._fabri_black_btn("IMPORT")
        self._btn_reset = self._fabri_black_btn("RESET")
        self._btn_export.clicked.connect(self._export_joints)
        self._btn_import.clicked.connect(self._import_joints)
        self._btn_reset.clicked.connect(self.home_clicked.emit)
        col_r.addWidget(self._btn_export)
        col_r.addWidget(self._btn_import)
        col_r.addWidget(self._btn_reset)
        col_r.addStretch(1)
        ax_outer.addLayout(col_r)

        tabs.addTab(axes_page, "Joints (rad)")

        pose_page = QWidget()
        pl = QVBoxLayout(pose_page)
        pl.addWidget(
            QLabel(
                "Cartesian pose (x, y, z, roll, pitch, yaw) — connect to your kinematics / MoveIt."
            )
        )
        pl.addStretch(1)
        tabs.addTab(pose_page, "Pose")

        arm_l.addWidget(tabs)

        pose_row = QHBoxLayout()
        pose_row.addWidget(QLabel("Select saved position:"))
        self._pose_combo = QComboBox()
        self._pose_combo.setObjectName("FabriCombo")
        self._pose_combo.addItems(["— None —", "home", "rest", "custom"])
        pose_row.addWidget(self._pose_combo, 1)
        self._btn_set_current = self._fabri_outline_btn("SET TO CURRENT")
        self._btn_set_current.clicked.connect(self.capture_clicked.emit)
        pose_row.addWidget(self._btn_set_current)
        arm_l.addLayout(pose_row)

        root.addWidget(arm)

        # —— Sections secondaires (cartes claires) ——
        tool = QGroupBox("TOOL COMMAND")
        tool.setObjectName("FabriSubCard")
        tl = QHBoxLayout(tool)
        tl.addWidget(QLabel("Current tool:"))
        self._tool_label = QLabel("No tool selected")
        self._tool_label.setObjectName("ToolStatus")
        tl.addWidget(self._tool_label, 1)
        self._btn_scan = QPushButton("SCAN")
        self._btn_scan.setObjectName("FabriBlackBtn")
        tl.addWidget(self._btn_scan)
        root.addWidget(tool)

        cal = QGroupBox("ROBOT CALIBRATION")
        cal.setObjectName("FabriSubCard")
        cl = QHBoxLayout(cal)
        self._btn_cal = QPushButton("Request new calibration")
        self._btn_cal.setObjectName("FabriOutlineBtn")
        cl.addWidget(self._btn_cal)
        cl.addStretch(1)
        root.addWidget(cal)

        self._free_btn = QPushButton("Free motion — sliders → robot")
        self._free_btn.setCheckable(True)
        self._free_btn.toggled.connect(self._on_free_toggle)
        self._free_btn.setObjectName("FabriFreeToggle")
        root.addWidget(self._free_btn)

        conn = QGroupBox("SERIAL (Arduino)")
        conn.setObjectName("FabriSubCard")
        cgrid = QGridLayout(conn)
        self._port_combo = QComboBox()
        self._port_combo.setEditable(True)
        self._baud_spin = QSpinBox()
        self._baud_spin.setRange(9600, 921600)
        self._baud_spin.setValue(115200)
        self._connect_btn = QPushButton("Connect")
        self._disconnect_btn = QPushButton("Disconnect")
        self._refresh_ports_btn = self._fabri_outline_btn("Refresh ports")
        self._connect_btn.setObjectName("FabriOutlineBtn")
        self._disconnect_btn.setObjectName("FabriOutlineBtn")
        self._refresh_ports_btn.setObjectName("FabriOutlineBtn")
        self._connect_btn.clicked.connect(self._on_connect_clicked)
        self._disconnect_btn.clicked.connect(self.disconnect_serial_clicked.emit)
        self._refresh_ports_btn.clicked.connect(self.refresh_serial_ports_clicked.emit)
        cgrid.addWidget(QLabel("Port"), 0, 0)
        cgrid.addWidget(self._port_combo, 0, 1)
        cgrid.addWidget(QLabel("Baud"), 1, 0)
        cgrid.addWidget(self._baud_spin, 1, 1)
        hb = QHBoxLayout()
        hb.setSpacing(8)
        hb.addWidget(self._connect_btn)
        hb.addWidget(self._disconnect_btn)
        hb.addWidget(self._refresh_ports_btn)
        cgrid.addLayout(hb, 2, 0, 1, 2)
        self._serial_link_lbl = QLabel("")
        self._serial_link_lbl.setObjectName("SerialLinkHint")
        self._serial_link_lbl.setVisible(False)
        self._serial_link_lbl.setWordWrap(True)
        cgrid.addWidget(self._serial_link_lbl, 3, 0, 1, 2)
        root.addWidget(conn)

        root.addStretch(1)
        self._apply_urdf_joint_limits_from_workspace()
        self._apply_joint_labels_from_urdf()
        self._refresh_pills()

    def _apply_joint_labels_from_urdf(self) -> None:
        """Libellés Jn·axe X|Y|Z depuis le URDF (même définition que RViz)."""
        try:
            import os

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
        for i in range(min(6, len(self._joint_row_labels))):
            jn = f"joint_{i + 1}"
            ax = axes.get(jn)
            if ax is None:
                continue
            tag = urdf_axis_dominant_label(ax)
            self._joint_row_labels[i].setText(f"J{i + 1} · {tag}")
            self._joint_row_labels[i].setToolTip(joint_motion_tooltip_fr(jn, ax))
        if len(self._joint_row_labels) > 6:
            self._joint_row_labels[6].setToolTip(
                "joint_7_left (prismatique, m) — ouverture pince, comme dans le SRDF."
            )

    def _apply_urdf_joint_limits_from_workspace(self) -> None:
        """Aligne les plages des curseurs sur ``robot.urdf`` (rad / m pince)."""
        try:
            from dexia_robot_interface.robot.kinematics import load_urdf_joint_limits_full
            from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path
        except ImportError:
            return
        path = resolve_default_urdf_path()
        if not path:
            return
        lim = load_urdf_joint_limits_full(path)
        if not lim:
            return
        for i in range(6):
            jn = f"joint_{i + 1}"
            e = lim.get(jn)
            if not e or e.get("type") not in ("revolute", "continuous"):
                continue
            lo = float(e["lower"])
            hi = float(e["upper"])
            self._spinners[i].setRange(lo, hi)
            self._sliders[i].setRange(int(round(lo * 10000)), int(round(hi * 10000)))
        g = lim.get("joint_7_left")
        if g and g.get("type") == "prismatic":
            lo = float(g["lower"])
            hi = float(g["upper"])
            self._spinners[6].setRange(lo, hi)
            self._sliders[6].setRange(int(round(lo * 1_000_000)), int(round(hi * 1_000_000)))

    def _export_joints(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Export joint positions",
            str(Path.home() / "dexia_joints.json"),
            "JSON (*.json)",
        )
        if not path:
            return
        data = {"joints_rad": self.get_joint_values(), "format": "7dof_arm+gripper_m"}
        try:
            Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")
        except OSError:
            pass

    def _import_joints(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Import joint positions",
            str(Path.home()),
            "JSON (*.json)",
        )
        if not path:
            return
        try:
            raw = json.loads(Path(path).read_text(encoding="utf-8"))
            j = raw.get("joints_rad")
            if isinstance(j, list) and len(j) >= 6:
                vals = [float(x) for x in j[:7]]
                if len(vals) == 6:
                    vals.append(0.0)
                self.set_joint_values(vals)
        except (OSError, json.JSONDecodeError, ValueError, TypeError):
            pass

    def _on_free_toggle(self, on: bool) -> None:
        self._free_motion = on
        self.free_motion_toggled.emit(on)

    def set_free_motion_ui(self, on: bool) -> None:
        self._free_btn.blockSignals(True)
        self._free_btn.setChecked(on)
        self._free_btn.blockSignals(False)
        self._free_motion = on

    def is_free_motion(self) -> bool:
        return self._free_motion

    def set_serial_link_active(self, active: bool, detail: str = "") -> None:
        """Retour visuel type studio quand le port série est ouvert (bras joignable)."""
        self._serial_link_lbl.setVisible(active)
        if active and detail:
            self._serial_link_lbl.setText(
                f"● Lien série actif — {detail}. Les ordres MOVE / free motion partent vers le bras."
            )
        elif active:
            self._serial_link_lbl.setText(
                "● Lien série actif. Les ordres MOVE / free motion partent vers le bras."
            )
        else:
            self._serial_link_lbl.clear()

    def set_ports(self, ports: list[str]) -> None:
        self._port_combo.clear()
        self._port_combo.addItems(ports)

    def get_joint_values(self) -> list[float]:
        return [s.value() for s in self._spinners]

    def set_joint_values(self, joints: list[float]) -> None:
        if len(joints) < 6:
            return
        n = min(7, len(joints))
        for i in range(n):
            v = float(joints[i])
            self._spinners[i].blockSignals(True)
            self._sliders[i].blockSignals(True)
            self._spinners[i].setValue(v)
            if i < 6:
                self._sliders[i].setValue(int(round(v * 10000)))
            else:
                self._sliders[i].setValue(int(round(v * 1000000)))
            self._spinners[i].blockSignals(False)
            self._sliders[i].blockSignals(False)
        self._refresh_pills()

    def _emit_joints(self) -> None:
        if self._free_motion:
            self.joints_changed.emit(self.get_joint_values())

    def _on_connect_clicked(self) -> None:
        port = self._port_combo.currentText().strip()
        baud = int(self._baud_spin.value())
        if port:
            self.connect_serial_clicked.emit(port, baud)
