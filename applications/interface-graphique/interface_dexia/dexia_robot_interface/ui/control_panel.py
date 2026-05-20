"""Modern teleoperation control panel for DeXia."""

from __future__ import annotations

import math

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QButtonGroup,
    QDoubleSpinBox,
    QFrame,
    QGraphicsBlurEffect,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.widgets_modern import AccentSlider, GhostButton, ModernCard, PrimaryButton


class ControlPanel(QFrame):
    joints_changed = Signal(list)
    save_position_clicked = Signal()
    trajectory_save_clicked = Signal()
    trajectory_play_clicked = Signal()
    trajectory_clear_clicked = Signal()
    connect_serial_clicked = Signal(str, int)
    disconnect_serial_clicked = Signal()
    refresh_serial_ports_clicked = Signal()
    free_motion_toggled = Signal(bool)
    home_clicked = Signal()
    move_axes_clicked = Signal()  # curseurs → consigne articulaire immédiate
    run_program_clicked = Signal()  # même chaîne que ▶ : programme Blockly complet
    cancel_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ControlPanel")
        self._sliders: list[QSlider] = []
        self._spinners: list[QDoubleSpinBox] = []
        self._pills: list[QLabel] = []
        self._joint_labels: list[QLabel] = []
        self._free_motion = False
        self._build()

    def _primary_btn(self, text: str) -> QPushButton:
        b = PrimaryButton(text)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        return b

    def _secondary_btn(self, text: str) -> QPushButton:
        b = GhostButton(text)
        b.setObjectName("SecondaryBtn")
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        return b

    def _traj_tool_btn(self, text: str, object_name: str) -> QPushButton:
        b = QPushButton(text)
        b.setObjectName(object_name)
        b.setCursor(Qt.CursorShape.PointingHandCursor)
        b.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        b.setSizePolicy(QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed)
        return b

    def _build(self) -> None:
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        root = QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(6)

        shell = ModernCard()
        shell.setObjectName("SurfaceCard")
        shell.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        shell_l = QVBoxLayout(shell)
        shell_l.setContentsMargins(10, 10, 10, 10)
        shell_l.setSpacing(12)

        self._interface_zone = QWidget()
        zone_l = QVBoxLayout(self._interface_zone)
        zone_l.setContentsMargins(0, 0, 0, 0)
        zone_l.setSpacing(12)

        title = QLabel("Pilotage")
        title.setObjectName("SectionTitle")
        subtitle = QLabel("Consigne articulaire · liaison série")
        subtitle.setObjectName("SectionHint")
        zone_l.addWidget(title)
        zone_l.addWidget(subtitle)

        action_row = QHBoxLayout()
        self._btn_save = self._primary_btn("Ajouter au programme")
        self._btn_exec = self._primary_btn("Exécuter le programme")
        self._btn_exec.setToolTip("Exécute le script Blockly sur le bras (ordre des blocs → MoveIt / ROS / série).")
        self._btn_save.clicked.connect(self.save_position_clicked.emit)
        self._btn_exec.clicked.connect(self.run_program_clicked.emit)
        for b in (self._btn_save, self._btn_exec):
            action_row.addWidget(b)
        zone_l.addLayout(action_row)

        traj_bar = QFrame()
        traj_bar.setObjectName("TrajectoryToolbar")
        traj_bar.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        traj_row = QHBoxLayout(traj_bar)
        traj_row.setContentsMargins(10, 8, 10, 8)
        traj_row.setSpacing(10)

        self._btn_traj_save = self._traj_tool_btn("Enregistrer", "TrajSaveBtn")
        self._btn_traj_play = self._traj_tool_btn("▶  Lancer", "TrajPlayBtn")
        self._btn_traj_save.setToolTip(
            "Enregistrer la pose actuelle (7 angles) dans la trajectoire."
        )
        self._btn_traj_play.setToolTip(
            "Rejouer toutes les poses enregistrées dans l'ordre."
        )
        self._btn_traj_save.clicked.connect(self.trajectory_save_clicked.emit)
        self._btn_traj_play.clicked.connect(self.trajectory_play_clicked.emit)
        traj_row.addWidget(self._btn_traj_save)
        traj_row.addWidget(self._btn_traj_play)
        self._btn_traj_clear = self._traj_tool_btn("Effacer", "TrajClearBtn")
        self._btn_traj_clear.setToolTip("Supprimer toutes les poses enregistrées.")
        self._btn_traj_clear.clicked.connect(self.trajectory_clear_clicked.emit)
        traj_row.addWidget(self._btn_traj_clear)
        self._btn_home = self._traj_tool_btn("0", "TrajHomeBtn")
        self._btn_home.setToolTip(
            "Position initiale : articulations à zéro (neutre, comme au démarrage du firmware)."
        )
        self._btn_home.clicked.connect(self.home_clicked.emit)
        traj_row.addWidget(self._btn_home)
        self._lbl_traj_count = QLabel("Poses : 0")
        self._lbl_traj_count.setObjectName("TrajectoryCountLabel")
        traj_row.addWidget(self._lbl_traj_count)
        traj_row.addStretch(1)
        zone_l.addWidget(traj_bar)

        # Conteneur dédié : les lignes sont insérées en tête pour afficher J1 en bas,
        # J6 et la pince vers le haut (ordre visuel inversé par rapport à l’index joint).
        joints_wrap = QWidget()
        joints_v = QVBoxLayout(joints_wrap)
        joints_v.setContentsMargins(0, 0, 0, 0)
        joints_v.setSpacing(12)
        zone_l.addWidget(joints_wrap)

        self._sliders.clear()
        self._spinners.clear()
        self._pills.clear()
        self._joint_labels.clear()
        for i in range(7):
            row = QHBoxLayout()
            lab = QLabel(f"J{i + 1}" if i < 6 else "Gripper")
            lab.setObjectName("JointAxisLabel")
            self._joint_labels.append(lab)
            lab.setMinimumWidth(78)
            row.addWidget(lab)

            slider = AccentSlider(Qt.Orientation.Horizontal)
            if i < 6:
                slider.setRange(-62832, 62832)
            else:
                slider.setRange(0, 20000)
            row.addWidget(slider, 1)

            spin = QDoubleSpinBox()
            if i < 6:
                spin.setRange(-6.2832, 6.2832)
                spin.setDecimals(4)
            else:
                spin.setRange(0.0, 0.02)
                spin.setDecimals(5)
            spin.setSingleStep(0.01 if i < 6 else 0.0005)
            spin.setFixedWidth(96)
            row.addWidget(spin)

            pill = QLabel("000")
            pill.setObjectName("FabriValuePill")
            pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
            pill.setFixedWidth(54)
            row.addWidget(pill)
            joints_v.insertLayout(0, row)

            def _mk_slider(idx: int):
                def _on(v: int) -> None:
                    val = v / 10000.0 if idx < 6 else v / 1000000.0
                    self._spinners[idx].blockSignals(True)
                    self._spinners[idx].setValue(val)
                    self._spinners[idx].blockSignals(False)
                    self._refresh_pills()
                    self._emit_joints()

                return _on

            def _mk_spin(idx: int):
                def _on(_v: float) -> None:
                    val = self._spinners[idx].value()
                    self._sliders[idx].blockSignals(True)
                    if idx < 6:
                        self._sliders[idx].setValue(int(round(val * 10000)))
                    else:
                        self._sliders[idx].setValue(int(round(val * 1000000)))
                    self._sliders[idx].blockSignals(False)
                    self._refresh_pills()
                    self._emit_joints()

                return _on

            slider.valueChanged.connect(_mk_slider(i))
            spin.valueChanged.connect(_mk_spin(i))
            self._sliders.append(slider)
            self._spinners.append(spin)
            self._pills.append(pill)

        mode_row = QHBoxLayout()
        self._btn_manette = self._secondary_btn("Manette")
        self._btn_interface = self._secondary_btn("Interface")
        self._btn_manette.setStyleSheet(
            "QPushButton { background: rgba(255,255,255,0.08); color:#e8eeff; border:1px solid rgba(255,255,255,0.16); border-radius:12px; font-weight:700; }"
            "QPushButton:checked { background: rgba(255,206,10,0.22); color:#ffda4b; border:1px solid rgba(255,206,10,0.75); font-weight:800; }"
        )
        self._btn_interface.setStyleSheet(
            "QPushButton { background: rgba(255,255,255,0.08); color:#e8eeff; border:1px solid rgba(255,255,255,0.16); border-radius:12px; font-weight:700; }"
            "QPushButton:checked { background: rgba(255,206,10,0.22); color:#ffda4b; border:1px solid rgba(255,206,10,0.75); font-weight:800; }"
        )
        mode_row.addWidget(self._btn_manette)
        mode_row.addWidget(self._btn_interface)
        shell_l.addLayout(mode_row)

        info_box = QFrame()
        info_box.setObjectName("ControlInfoBox")
        info_box.setStyleSheet(
            "QFrame#ControlInfoBox {"
            "background: rgba(86, 112, 180, 0.10);"
            "border: 1px solid rgba(120, 148, 220, 0.30);"
            "border-radius: 12px;"
            "}"
        )
        info_l = QVBoxLayout(info_box)
        info_l.setContentsMargins(12, 10, 12, 10)
        info_l.setSpacing(6)

        info_title = QLabel("Statut & Conseils")
        info_title.setStyleSheet("font-weight: 800; color: #dfe9ff; font-size: 13px;")
        info_l.addWidget(info_title)

        self._serial_link_lbl = QLabel("Mode simulation actif.")
        self._serial_link_lbl.setObjectName("SectionHint")
        self._serial_link_lbl.setVisible(True)
        info_l.addWidget(self._serial_link_lbl)

        info_tip = QLabel("Astuce: utilisez « Manette » ou « Interface » pour changer rapidement de mode.")
        info_tip.setWordWrap(True)
        info_tip.setObjectName("SectionHint")
        info_l.addWidget(info_tip)

        zone_l.addWidget(info_box)

        shell_l.addWidget(self._interface_zone, 1)

        # Le panneau principal doit occuper toute la hauteur disponible (pas d'espace vide dessous).
        self._btn_manette.setCheckable(True)
        self._btn_interface.setCheckable(True)
        self._mode_group = QButtonGroup(self)
        self._mode_group.setExclusive(True)
        self._mode_group.addButton(self._btn_manette, 0)
        self._mode_group.addButton(self._btn_interface, 1)
        # Sécurité: le style "checked" peut changer sans idClicked selon le focus/clic.
        # On se branche directement sur toggled pour garantir le switch de mode.
        self._btn_manette.toggled.connect(
            lambda checked: self._set_input_mode("manette") if checked else None
        )
        self._btn_interface.toggled.connect(
            lambda checked: self._set_input_mode("interface") if checked else None
        )
        self._interface_blur = QGraphicsBlurEffect(self._interface_zone)
        self._interface_blur.setBlurRadius(18)
        self._manette_overlay = QFrame(self._interface_zone)
        self._manette_overlay.setStyleSheet(
            "background: rgba(8, 12, 24, 0.28);"
            "border: 1px solid rgba(255, 206, 10, 0.20);"
            "border-radius: 10px;"
        )
        self._manette_overlay.hide()
        self._interface_zone.setGraphicsEffect(None)
        self._set_input_mode("interface")
        root.addWidget(shell, 1)
        self._apply_urdf_joint_limits_from_workspace()
        self._apply_joint_labels_from_urdf()
        self._refresh_pills()

    def _set_input_mode(self, mode: str) -> None:
        manette = mode == "manette"
        # Evite les boucles de signaux toggled.
        self._btn_manette.blockSignals(True)
        self._btn_interface.blockSignals(True)
        self._btn_manette.setChecked(manette)
        self._btn_interface.setChecked(not manette)
        self._btn_manette.blockSignals(False)
        self._btn_interface.blockSignals(False)
        self._interface_zone.setEnabled(not manette)
        # Mode manette: flou + voile pour rendre clairement la zone inactive.
        if manette:
            self._interface_zone.setGraphicsEffect(self._interface_blur)
            self._manette_overlay.setGeometry(self._interface_zone.rect())
            self._manette_overlay.show()
            self._manette_overlay.raise_()
        else:
            self._interface_zone.setGraphicsEffect(None)
            self._manette_overlay.hide()
        if manette:
            self._serial_link_lbl.setText("Mode manette actif — commandes interface desactivees.")
        else:
            self._serial_link_lbl.setText("Mode simulation actif.")

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        if hasattr(self, "_manette_overlay") and self._manette_overlay.isVisible():
            self._manette_overlay.setGeometry(self._interface_zone.rect())

    def _refresh_pills(self) -> None:
        for i, sp in enumerate(self._spinners):
            if i >= len(self._pills):
                break
            if i < 6:
                deg = (math.degrees(sp.value()) + 180.0) % 360.0 - 180.0
                self._pills[i].setText(f"{int(round(deg)):+04d}")
            else:
                self._pills[i].setText(f"{sp.value() * 1000.0:04.0f}")

    def _apply_joint_labels_from_urdf(self) -> None:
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
        for i in range(min(6, len(self._joint_labels))):
            jn = f"joint_{i + 1}"
            ax = axes.get(jn)
            if ax is None:
                continue
            tag = urdf_axis_dominant_label(ax)
            self._joint_labels[i].setText(f"J{i + 1} · {tag}")
            self._joint_labels[i].setToolTip(joint_motion_tooltip_fr(jn, ax))

    def _apply_urdf_joint_limits_from_workspace(self) -> None:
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
            e = lim.get(f"joint_{i + 1}")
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

    def _on_free_toggle(self, on: bool) -> None:
        self._free_motion = on
        self._free_btn.setText("Mouvement libre : ON" if on else "Mouvement libre : OFF")
        self.free_motion_toggled.emit(on)

    def set_free_motion_ui(self, on: bool) -> None:
        if hasattr(self, "_free_btn"):
            self._free_btn.blockSignals(True)
            self._free_btn.setChecked(on)
            self._free_btn.blockSignals(False)
        self._free_motion = on
        if hasattr(self, "_free_btn"):
            self._free_btn.setText("Mouvement libre : ON" if on else "Mouvement libre : OFF")

    def is_free_motion(self) -> bool:
        return self._free_motion

    def set_serial_link_active(self, active: bool, detail: str = "") -> None:
        if not hasattr(self, "_serial_link_lbl"):
            return
        if active:
            self._serial_link_lbl.setText(
                f"● Liaison serie active — {detail}" if detail else "● Liaison serie active"
            )
        else:
            self._serial_link_lbl.setText("Mode simulation actif.")
        self._serial_link_lbl.setVisible(True)

    def set_ports(self, ports: list[str]) -> None:
        if not hasattr(self, "_port_combo"):
            return
        self._port_combo.clear()
        self._port_combo.addItems(ports)

    def get_joint_values(self) -> list[float]:
        return [s.value() for s in self._spinners]

    def set_trajectory_pose_count(self, n: int) -> None:
        if hasattr(self, "_lbl_traj_count"):
            self._lbl_traj_count.setText(f"Poses : {int(max(0, n))}")

    def set_trajectory_busy(self, busy: bool) -> None:
        """Pendant le lancement : désactive Enregistrer / Lancer / Effacer pour éviter les courses."""
        if hasattr(self, "_btn_traj_save"):
            self._btn_traj_save.setEnabled(not busy)
        if hasattr(self, "_btn_traj_play"):
            self._btn_traj_play.setEnabled(not busy)
        if hasattr(self, "_btn_traj_clear"):
            self._btn_traj_clear.setEnabled(not busy)
        if hasattr(self, "_btn_home"):
            self._btn_home.setEnabled(not busy)

    def set_joint_values(self, joints: list[float]) -> None:
        if len(joints) < 6:
            return
        n = min(7, len(joints))
        for i in range(n):
            v = float(joints[i])
            self._spinners[i].blockSignals(True)
            self._sliders[i].blockSignals(True)
            self._spinners[i].setValue(v)
            self._sliders[i].setValue(int(round(v * (10000 if i < 6 else 1000000))))
            self._spinners[i].blockSignals(False)
            self._sliders[i].blockSignals(False)
        self._refresh_pills()

    def _emit_joints(self) -> None:
        # Liaison directe UI -> robot : chaque changement de curseur/spinbox envoie
        # immédiatement la consigne articulaire correspondante.
        self.joints_changed.emit(self.get_joint_values())

    def _on_connect_clicked(self) -> None:
        if not hasattr(self, "_port_combo") or not hasattr(self, "_baud_spin"):
            return
        port = self._port_combo.currentText().strip()
        if port:
            self.connect_serial_clicked.emit(port, int(self._baud_spin.value()))
