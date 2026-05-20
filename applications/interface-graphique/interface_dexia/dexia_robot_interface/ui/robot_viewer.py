"""Modern robot monitor panel."""

from __future__ import annotations

import math
import os
import random
from typing import Any, Optional

from PySide6.QtCore import QEvent, QObject, QEasingCurve, QPointF, QPropertyAnimation, Qt, QTimer, Signal
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QLinearGradient,
    QPainter,
    QPen,
    QPixmap,
    QRadialGradient,
)
from PySide6.QtWidgets import (
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QGraphicsDropShadowEffect,
    QGraphicsOpacityEffect,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QToolButton,
    QSizePolicy,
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
from dexia_robot_interface.ui.theme import THEME_LIGHT, dexia_logo_pixmap, saved_theme_mode
from dexia_robot_interface.ui.widgets_modern import ModernCard


class _ShutterCloseOverlay(QWidget):
    """Volet sombre qui se referme sur la vue 3D avant retrait du contexte OpenGL."""

    finished = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self._t = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(16)
        self._timer.timeout.connect(self._step)

    def start_animation(self) -> None:
        self._t = 0.0
        self.show()
        self.raise_()
        self._timer.start()

    def _step(self) -> None:
        self._t = min(1.0, self._t + 0.085 + 0.12 * (1.0 - self._t))
        self.update()
        if self._t >= 1.0:
            self._timer.stop()
            self.finished.emit()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        w, h = max(1, self.width()), max(1, self.height())
        ease = 1.0 - (1.0 - self._t) ** 2
        cover = (h * 0.52) * ease + 1.0
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        top = QColor(6, 8, 18)
        mid = QColor(12, 16, 32)
        g_top = QLinearGradient(0, 0, 0, cover)
        g_top.setColorAt(0.0, top)
        g_top.setColorAt(1.0, mid)
        p.fillRect(0, 0, w, int(cover), g_top)
        g_bot = QLinearGradient(0, h - cover, 0, h)
        g_bot.setColorAt(0.0, mid)
        g_bot.setColorAt(1.0, top)
        p.fillRect(0, int(h - cover), w, int(cover) + 1, g_bot)
        seam = int(h * 0.5)
        alpha = int(70 + 120 * math.sin(self._t * math.pi))
        pen = QPen(QColor(255, 206, 10, min(220, alpha)))
        pen.setWidthF(1.4)
        p.setPen(pen)
        p.drawLine(0, seam, w, seam)


class Viewer3DStoppedCanvas(QWidget):
    """Écran d’arrêt 3D : particules, halo logo, balayage d’introduction."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ViewerStopCanvas")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._phase = 0.0
        self._intro = 0.0
        self._particles: list[tuple[float, float, float, float, float]] = []
        self._logo_pm: Optional[QPixmap] = None
        self._anim = QTimer(self)
        self._anim.setInterval(32)
        self._anim.timeout.connect(self._tick)

    def reset_intro(self) -> None:
        self._intro = 0.0

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        self.reset_intro()
        if not self._anim.isActive():
            self._anim.start()

    def hideEvent(self, event) -> None:  # noqa: N802
        super().hideEvent(event)
        self._anim.stop()

    def _tick(self) -> None:
        self._phase += 0.033
        if self._intro < 1.0:
            self._intro = min(1.0, self._intro + 0.055)
        self.update()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        rng = random.Random(31)
        self._particles = [
            (
                rng.random(),
                rng.random(),
                0.5 + rng.random() * 1.6,
                0.2 + rng.random() * 0.85,
                rng.random() * math.tau,
            )
            for _ in range(42)
        ]
        self._reload_logo()

    def _reload_logo(self) -> None:
        from PySide6.QtGui import QGuiApplication

        scr = QGuiApplication.primaryScreen()
        dpr = float(scr.devicePixelRatio()) if scr is not None else 1.0
        side = min(self.width(), self.height())
        lh = max(64, min(168, int(side * 0.22)))
        self._logo_pm = dexia_logo_pixmap(lh, device_pixel_ratio=dpr)

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = max(1, self.width()), max(1, self.height())
        rect = self.rect()
        is_light = saved_theme_mode() == THEME_LIGHT

        g = QLinearGradient(0.0, 0.0, float(w), float(h))
        if is_light:
            g.setColorAt(0.0, QColor(245, 249, 255))
            g.setColorAt(0.55, QColor(229, 238, 252))
            g.setColorAt(1.0, QColor(214, 226, 247))
        else:
            g.setColorAt(0.0, QColor(5, 7, 16))
            g.setColorAt(0.5, QColor(10, 14, 30))
            g.setColorAt(1.0, QColor(4, 5, 12))
        p.fillRect(rect, g)

        # Accent diagonal wash for a more premium dynamic background.
        wash = QLinearGradient(0.0, float(h), float(w), 0.0)
        if is_light:
            wash.setColorAt(0.0, QColor(255, 255, 255, 0))
            wash.setColorAt(0.5, QColor(255, 255, 255, 30))
            wash.setColorAt(1.0, QColor(120, 150, 230, 22))
        else:
            wash.setColorAt(0.0, QColor(0, 0, 0, 0))
            wash.setColorAt(0.5, QColor(70, 95, 170, 22))
            wash.setColorAt(1.0, QColor(255, 210, 70, 12))
        p.fillRect(rect, wash)

        cx, cy = w * 0.5, h * 0.38
        for i, r0 in enumerate((72.0, 130.0, 200.0)):
            pulse = 0.5 + 0.5 * math.sin(self._phase * 0.85 + i * 0.5)
            rad = r0 * (0.95 + 0.05 * math.sin(self._phase * 0.4 + i))
            rg = QRadialGradient(cx, cy, rad)
            if is_light:
                rg.setColorAt(0.0, QColor(255, 209, 45, int(26 + 28 * pulse)))
                rg.setColorAt(0.55, QColor(86, 124, 217, int(12 + 18 * pulse)))
            else:
                rg.setColorAt(0.0, QColor(255, 206, 10, int(18 + 32 * pulse)))
                rg.setColorAt(0.55, QColor(60, 90, 200, int(8 + 14 * pulse)))
            rg.setColorAt(1.0, QColor(0, 0, 0, 0))
            p.setBrush(QBrush(rg))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawEllipse(QPointF(cx, cy), rad, rad)

        # Soft ambient blobs to create depth and composition.
        orb_l = QRadialGradient(w * 0.22, h * 0.28, max(140.0, min(w, h) * 0.26))
        orb_r = QRadialGradient(w * 0.78, h * 0.74, max(130.0, min(w, h) * 0.24))
        if is_light:
            orb_l.setColorAt(0.0, QColor(255, 214, 90, 26))
            orb_l.setColorAt(1.0, QColor(255, 255, 255, 0))
            orb_r.setColorAt(0.0, QColor(100, 135, 225, 24))
            orb_r.setColorAt(1.0, QColor(255, 255, 255, 0))
        else:
            orb_l.setColorAt(0.0, QColor(255, 208, 70, 18))
            orb_l.setColorAt(1.0, QColor(0, 0, 0, 0))
            orb_r.setColorAt(0.0, QColor(70, 105, 205, 16))
            orb_r.setColorAt(1.0, QColor(0, 0, 0, 0))
        p.fillRect(rect, orb_l)
        p.fillRect(rect, orb_r)

        p.setCompositionMode(QPainter.CompositionMode.CompositionMode_Plus)
        for nx, ny, sz, spd, ph in self._particles:
            ox = math.sin(self._phase * spd + ph) * 10.0
            oy = math.cos(self._phase * (spd * 0.8) + ph) * 8.0
            px = nx * w + ox
            py = ny * h + oy
            t = 0.5 + 0.5 * math.sin(self._phase * 1.05 + ph)
            if is_light:
                p.setBrush(QColor(98, 126, 205, int(18 + 40 * t)))
            else:
                p.setBrush(QColor(255, 210, 120, int(22 + 55 * t)))
            p.setPen(Qt.PenStyle.NoPen)
            pr = sz * (1.0 + 0.2 * math.sin(self._phase * 1.2 + ph))
            p.drawEllipse(QPointF(px, py), pr, pr)
        p.setCompositionMode(QPainter.CompositionMode.CompositionMode_SourceOver)

        # Center glass card behind logo and text for immediate readability.
        card_w = int(min(w * 0.52, 580))
        card_h = int(min(h * 0.45, 330))
        card_x = int(cx - card_w * 0.5)
        card_y = int(cy - card_h * 0.43)
        card_r = rect.adjusted(card_x, card_y, -(w - card_x - card_w), -(h - card_y - card_h))
        card_grad = QLinearGradient(float(card_x), float(card_y), float(card_x), float(card_y + card_h))
        if is_light:
            card_grad.setColorAt(0.0, QColor(255, 255, 255, 156))
            card_grad.setColorAt(1.0, QColor(244, 249, 255, 134))
            card_border = QColor(171, 191, 232, 170)
        else:
            card_grad.setColorAt(0.0, QColor(20, 30, 58, 120))
            card_grad.setColorAt(1.0, QColor(12, 20, 42, 98))
            card_border = QColor(132, 166, 240, 122)
        p.setBrush(card_grad)
        p.setPen(QPen(card_border, 1.2))
        p.drawRoundedRect(card_r, 18.0, 18.0)

        # Thin animated border glow.
        glow = 0.5 + 0.5 * math.sin(self._phase * 0.95)
        if is_light:
            glow_col = QColor(255, 210, 70, int(45 + 45 * glow))
        else:
            glow_col = QColor(255, 206, 10, int(35 + 55 * glow))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(glow_col, 1.0))
        p.drawRoundedRect(card_r.adjusted(1, 1, -1, -1), 17.0, 17.0)

        if self._intro < 1.0:
            sweep_y = h * (0.12 + 0.76 * self._intro)
            band = QLinearGradient(0.0, sweep_y - 40, 0.0, sweep_y + 40)
            if is_light:
                band.setColorAt(0.0, QColor(255, 244, 196, 0))
                band.setColorAt(0.45, QColor(255, 235, 160, int(80 * (1.0 - self._intro * 0.35))))
                band.setColorAt(1.0, QColor(255, 244, 196, 0))
            else:
                band.setColorAt(0.0, QColor(255, 230, 160, 0))
                band.setColorAt(0.45, QColor(255, 240, 200, int(90 * (1.0 - self._intro * 0.35))))
                band.setColorAt(1.0, QColor(255, 230, 160, 0))
            p.fillRect(0, int(sweep_y - 42), w, 84, band)

        scale_logo = 1.0 + 0.02 * math.sin(self._phase * 0.95)
        if self._logo_pm is not None and not self._logo_pm.isNull():
            pm = self._logo_pm
            dpr = max(1.0, float(pm.devicePixelRatio()))
            lw = max(1, int(round(pm.width() / dpr)))
            lh = max(1, int(round(pm.height() / dpr)))
            tw, th = int(lw * scale_logo), int(lh * scale_logo)
            x0 = (w - tw) // 2
            y0 = int(cy - th * 0.55)
            p.save()
            p.setOpacity(0.88 + 0.12 * math.sin(self._phase * 0.88))
            p.drawPixmap(x0, y0, tw, th, pm)
            p.restore()

        title_font = QFont()
        title_font.setWeight(QFont.Weight.Black)
        title_font.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 1.0)
        title_font.setPixelSize(max(15, min(22, w // 28)))
        p.setFont(title_font)
        title = "Vue 3D arrêtée"
        twt = p.fontMetrics().horizontalAdvance(title)
        tx = (w - twt) // 2
        ty = int(cy + max(52, h * 0.12))
        if is_light:
            p.setPen(QColor(94, 124, 205, 55))
        else:
            p.setPen(QColor(255, 206, 10, 40))
        p.drawText(tx + 1, ty + 1, title)
        if is_light:
            p.setPen(QColor(44, 63, 116, int(225 + 20 * math.sin(self._phase * 0.7))))
        else:
            p.setPen(QColor(255, 224, 130, int(220 + 30 * math.sin(self._phase * 0.7))))
        p.drawText(tx, ty, title)

        sub_font = QFont()
        sub_font.setWeight(QFont.Weight.DemiBold)
        sub_font.setPixelSize(max(11, min(13, w // 48)))
        p.setFont(sub_font)
        if is_light:
            p.setPen(QColor(88, 106, 150, int(170 + 50 * math.sin(self._phase * 0.55))))
        else:
            p.setPen(QColor(180, 198, 235, int(150 + 70 * math.sin(self._phase * 0.55))))
        sub = "Rendu OpenGL désactivé · « Lancer 3D » pour reprendre"
        p.drawText(rect.adjusted(20, 0, -20, -18), Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignBottom, sub)


class RobotViewerPanel(QFrame):
    reset_estop_clicked = Signal()
    learning_mode_toggled = Signal(bool)
    # Émis depuis le thread Blockly ; file Qt → fil UI (objets 3D).
    simulation_object_queued = Signal(object)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("RobotViewerPanel")
        self._arm3d: Optional[DexiaArm3DWidget] = None
        self._arm_active = False
        self._auto_3d_exposure_attempts = 0
        self._stop_anim: Optional[QPropertyAnimation] = None
        self.simulation_object_queued.connect(self._apply_simulation_object_slot)
        self._build()

    def _build(self) -> None:
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        root = QVBoxLayout(self)
        self._main_layout = root
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(6)

        header = QHBoxLayout()
        title = QLabel("Suivi robot")
        title.setObjectName("SectionTitle")
        hint = QLabel("État · télémétrie")
        hint.setObjectName("SectionHint")
        tbox = QVBoxLayout()
        tbox.addWidget(title)
        tbox.addWidget(hint)
        header.addLayout(tbox, 1)
        self._conn_lbl = QLabel("")
        self._conn_lbl.setObjectName("SectionHint")
        header.addWidget(self._conn_lbl)
        root.addLayout(header)

        viewer_card = ModernCard()
        viewer_card.setObjectName("ViewerCard")
        viewer_card.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        viewer_l = QVBoxLayout(viewer_card)
        viewer_l.setContentsMargins(6, 6, 6, 6)
        viewer_l.setSpacing(6)

        # Toggle télémétrie : doit rester visible même quand la télémétrie est masquée.
        telem_toggle_row = QHBoxLayout()
        telem_toggle_row.setContentsMargins(2, 0, 2, 0)
        telem_toggle_row.setSpacing(8)
        telem_toggle_row.addStretch(1)
        self._telem_toggle = QToolButton()
        self._telem_toggle.setObjectName("TelemetryToggleBtn")
        self._telem_toggle.setCheckable(True)
        self._telem_toggle.setChecked(True)
        self._telem_toggle.setArrowType(Qt.ArrowType.DownArrow)
        self._telem_toggle.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonIconOnly)
        self._telem_toggle.setFixedSize(28, 28)
        self._telem_toggle.clicked.connect(self._on_toggle_telem)
        telem_toggle_row.addWidget(self._telem_toggle, 0, Qt.AlignmentFlag.AlignRight)
        viewer_l.addLayout(telem_toggle_row)

        view3d = QWidget()
        view3d.setObjectName("Viewer3DWrap")
        view3d.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        v3 = QVBoxLayout(view3d)
        v3.setContentsMargins(0, 0, 0, 0)
        v3.setSpacing(8)

        # ScrollArea sans barres : découpe strictement la zone 3D (évite chevauchement boutons / effets).
        self._viewport_scroll = QScrollArea(view3d)
        self._viewport_scroll.setObjectName("ViewerViewportScroll")
        self._viewport_scroll.setWidgetResizable(True)
        self._viewport_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._viewport_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._viewport_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._viewport_scroll.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._viewport_scroll.setMinimumHeight(200)
        self._viewport_scroll.setStyleSheet("#ViewerViewportScroll { background: transparent; border: none; }")

        self._viewport = QFrame()
        self._viewport.setObjectName("RvizViewport")
        self._viewport.setMinimumSize(0, 0)
        self._viewport.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        vp = QVBoxLayout(self._viewport)
        vp.setContentsMargins(4, 4, 4, 4)
        vp.setSpacing(0)
        self._arm_host = QFrame()
        self._arm_host.setObjectName("Arm3DHost")
        self._arm_host_layout = QVBoxLayout(self._arm_host)
        self._arm_host_layout.setContentsMargins(0, 0, 0, 0)
        self._arm_label = QLabel("Démarrage de la vue 3D…")
        self._arm_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._arm_label.setWordWrap(True)
        self._arm_host_layout.addWidget(self._arm_label, 0, Qt.AlignmentFlag.AlignHCenter)

        # Panel affiché quand l’utilisateur arrête la vue 3D (canvas animé).
        self._stop_panel = QWidget()
        self._stop_panel.setObjectName("ViewerStopPanel")
        self._stop_panel.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        stop_l = QVBoxLayout(self._stop_panel)
        stop_l.setContentsMargins(12, 12, 12, 12)
        stop_l.setSpacing(0)
        self._stop_canvas = Viewer3DStoppedCanvas(self._stop_panel)
        stop_l.addWidget(self._stop_canvas, 1)
        self._stop_panel.setVisible(False)
        self._arm_host_layout.addWidget(self._stop_panel, 1)

        self._arm_host.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._shutter_overlay: Optional[_ShutterCloseOverlay] = None
        self._arm_host.installEventFilter(self)
        vp.addWidget(self._arm_host, 1)
        self._viewport_scroll.setWidget(self._viewport)
        v3.addWidget(self._viewport_scroll, 1)
        row = QHBoxLayout()
        self._btn_arm = QPushButton("Lancer 3D")
        self._btn_arm.setObjectName("ViewerActionBtn")
        self._btn_arm.setToolTip(
            "La vue 3D démarre automatiquement. Cliquez pour recentrer la caméra sur le bras "
            "ou recharger la vue si besoin."
        )
        self._btn_stop_arm = QPushButton("Arrêt 3D")
        self._btn_stop_arm.setObjectName("ViewerResetBtn")
        self._btn_stop_arm.setCheckable(True)
        self._btn_stop_arm.setChecked(False)
        self._btn_zoom_in = QPushButton("Zoom +")
        self._btn_zoom_out = QPushButton("Zoom −")
        for b in (self._btn_zoom_in, self._btn_zoom_out):
            b.setObjectName("ViewerZoomBtn")
        self._btn_arm.clicked.connect(self._on_launch_arm_model)
        self._btn_stop_arm.clicked.connect(self._on_stop_arm_model)
        self._btn_zoom_in.clicked.connect(self._on_arm_zoom_in)
        self._btn_zoom_out.clicked.connect(self._on_arm_zoom_out)
        row.addWidget(self._btn_arm)
        row.addWidget(self._btn_stop_arm)
        row.addWidget(self._btn_zoom_in)
        row.addWidget(self._btn_zoom_out)
        row.addStretch(1)
        v3.addLayout(row, 0)
        viewer_l.addWidget(view3d, 1)

        # (Boutons) Mode apprentissage / reset E-STOP : supprimés volontairement
        # pour simplifier l’interface (toggle télémétrie uniquement).
        root.addWidget(viewer_card, 4)

        telem = QGroupBox()
        telem.setObjectName("RobotTelemetryCard")
        self._telem_group = telem
        telem_l = QVBoxLayout(telem)
        telem_l.setContentsMargins(10, 10, 10, 10)
        telem_l.setSpacing(8)

        self._telem_body = QWidget()
        self._telem_body.setObjectName("TelemetryBody")
        grid = QGridLayout(self._telem_body)
        self._joint_labels = [QLabel("0.0000") for _ in range(7)]
        self._telem_joint_name_labels = [QLabel(f"J{i+1}" if i < 6 else "Gripper") for i in range(7)]
        for i, (n, v) in enumerate(zip(self._telem_joint_name_labels, self._joint_labels)):
            grid.addWidget(n, i, 0)
            grid.addWidget(v, i, 1)
        self._pos_labels = [QLabel("0.0000") for _ in range(3)]
        self._ori_labels = [QLabel("0.0000") for _ in range(3)]
        for i, name in enumerate(("X", "Y", "Z")):
            grid.addWidget(QLabel(name), i, 2)
            grid.addWidget(self._pos_labels[i], i, 3)
        for i, name in enumerate(("Roll", "Pitch", "Yaw")):
            grid.addWidget(QLabel(name), i + 3, 2)
            grid.addWidget(self._ori_labels[i], i + 3, 3)
        telem_l.addWidget(self._telem_body, 1)
        root.addWidget(telem, 1)
        self._main_layout.setStretchFactor(telem, 1)

        self._apply_telem_joint_labels_from_urdf()
        # Ne pas lancer OpenGL sur singleShot(0) : main.py appelle processEvents() avant la boucle
        # d’événements ; la fenêtre n’est pas encore exposée → segfaults fréquents (Mesa/Wayland).
        delay_ms = int(os.environ.get("DEXIA_3D_AUTO_LAUNCH_DELAY_MS", "450"))
        QTimer.singleShot(max(0, delay_ms), self._safe_auto_launch_3d)

    def _safe_auto_launch_3d(self) -> None:
        if os.environ.get("DEXIA_SKIP_AUTO_LAUNCH_3D", "").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }:
            return
        win = self.window()
        wh = win.windowHandle() if win is not None else None
        if wh is None or not wh.isExposed():
            self._auto_3d_exposure_attempts += 1
            if self._auto_3d_exposure_attempts > 200:
                return
            QTimer.singleShot(120, self._safe_auto_launch_3d)
            return
        self._auto_launch_3d()

    def _on_toggle_telem(self, checked: bool) -> None:
        expanded = bool(checked)
        if hasattr(self, "_telem_group"):
            self._telem_group.setVisible(expanded)
        if hasattr(self, "_main_layout"):
            self._main_layout.setStretchFactor(self._telem_group, 1 if expanded else 0)
        if hasattr(self, "_telem_toggle"):
            self._telem_toggle.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        # Force relayout côté 3D (caméra/viewport) lorsque la télémétrie se replie.
        if self._arm3d is not None:
            try:
                self._arm3d.reset_camera_fit()
            except Exception:
                pass

    def _auto_launch_3d(self) -> None:
        self._launch_arm_model_impl(quiet=True)

    def _apply_telem_joint_labels_from_urdf(self) -> None:
        try:
            from dexia_robot_interface.robot.urdf_scene import (
                get_revolute_joint_axes,
                urdf_axis_dominant_label,
            )
        except ImportError:
            return
        path = resolve_default_urdf_path()
        if not path or not os.path.isfile(path):
            return
        axes = get_revolute_joint_axes(path)
        for i in range(6):
            ax = axes.get(f"joint_{i+1}")
            if ax is not None:
                self._telem_joint_name_labels[i].setText(f"J{i+1}·{urdf_axis_dominant_label(ax)}")

    def _on_launch_arm_model(self) -> None:
        self._launch_arm_model_impl(quiet=False)

    def _launch_arm_model_impl(self, *, quiet: bool) -> bool:
        if self._arm_active and self._arm3d is not None:
            self._arm3d.reset_camera_fit()
            return True
        # Si l’utilisateur avait arrêté la vue 3D, on rétablit l’état normal.
        if hasattr(self, "_btn_stop_arm"):
            self._btn_stop_arm.setChecked(False)
        if hasattr(self, "_stop_panel"):
            self._stop_panel.setVisible(False)
            self._stop_panel.setGraphicsEffect(None)
        if hasattr(self, "_stop_canvas"):
            self._stop_canvas.setGraphicsEffect(None)
        if self._shutter_overlay is not None:
            self._shutter_overlay.deleteLater()
            self._shutter_overlay = None
        if not opengl_available():
            self._arm_label.setText(
                "Vue 3D indisponible — installez PyOpenGL puis redémarrez, ou cliquez sur « Lancer 3D »."
            )
            self._arm_label.show()
            if not quiet:
                QMessageBox.warning(self, "OpenGL", "Installez PyOpenGL et redémarrez.")
            return False
        urdf = resolve_default_urdf_path()
        if not urdf or not os.path.isfile(urdf):
            self._arm_label.setText("URDF introuvable — vérifiez l’installation Dexia.")
            self._arm_label.show()
            if not quiet:
                QMessageBox.warning(self, "URDF", "Fichier URDF introuvable.")
            return False
        self._arm_label.hide()
        if self._arm3d is None:
            self._arm3d = DexiaArm3DWidget(self._arm_host)
            self._arm_host_layout.addWidget(self._arm3d, 1)
        if not self._arm3d.load_urdf(urdf):
            self._arm_label.setText("Échec du chargement du modèle 3D.")
            self._arm_label.show()
            if not quiet:
                QMessageBox.warning(self, "3D", "Impossible de charger le modèle.")
            return False
        self._arm3d.reset_camera_fit()
        self._arm_active = True
        return True

    def _on_stop_arm_model(self) -> None:
        if self._arm3d is None:
            return
        if hasattr(self, "_btn_stop_arm"):
            self._btn_stop_arm.setChecked(True)
        if self._shutter_overlay is not None:
            self._shutter_overlay.deleteLater()
            self._shutter_overlay = None
        self._shutter_overlay = _ShutterCloseOverlay(self._arm_host)
        self._shutter_overlay.setGeometry(self._arm_host.rect())
        self._shutter_overlay.finished.connect(self._on_shutter_close_finished)
        self._shutter_overlay.start_animation()

    def _on_shutter_close_finished(self) -> None:
        if self._shutter_overlay is not None:
            self._shutter_overlay.hide()
            self._shutter_overlay.deleteLater()
            self._shutter_overlay = None
        if self._arm3d is not None:
            self._arm_host_layout.removeWidget(self._arm3d)
            self._arm3d.deleteLater()
            self._arm3d = None
        self._arm_active = False
        self._arm_label.hide()
        if hasattr(self, "_stop_panel"):
            self._stop_panel.setVisible(True)
            self._animate_stop_panel()

    def _animate_stop_panel(self) -> None:
        if not hasattr(self, "_stop_panel") or self._stop_panel is None:
            return
        if self._stop_anim is not None:
            try:
                self._stop_anim.stop()
            except Exception:
                pass
            self._stop_anim = None
        self._stop_panel.setGraphicsEffect(None)
        self._stop_canvas.reset_intro()
        eff = QGraphicsOpacityEffect(self._stop_canvas)
        self._stop_canvas.setGraphicsEffect(eff)
        eff.setOpacity(0.0)
        anim = QPropertyAnimation(eff, b"opacity", self._stop_canvas)
        anim.setDuration(380)
        anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.finished.connect(self._on_stop_panel_fade_finished)
        anim.start()
        self._stop_anim = anim

    def _on_stop_panel_fade_finished(self) -> None:
        if hasattr(self, "_stop_canvas"):
            self._stop_canvas.setGraphicsEffect(None)

    def _on_arm_zoom_in(self) -> None:
        if self._arm3d is not None:
            self._arm3d.zoom_in()

    def _on_arm_zoom_out(self) -> None:
        if self._arm3d is not None:
            self._arm3d.zoom_out()

    def eventFilter(self, obj: QObject, event: QEvent) -> bool:  # noqa: N802
        if obj is self._arm_host and event.type() == QEvent.Type.Resize:
            if self._shutter_overlay is not None:
                self._shutter_overlay.setGeometry(self._arm_host.rect())
        return super().eventFilter(obj, event)

    def post_simulation_object(self, spec: dict[str, Any]) -> None:
        """Thread-safe : ajoute un objet à la vue 3D (ex. pendant l’exécution Blockly)."""
        self.simulation_object_queued.emit(spec)

    def _apply_simulation_object_slot(self, spec: object) -> None:
        if not isinstance(spec, dict) or self._arm3d is None or not self._arm_active:
            return
        self._arm3d.add_simulation_object(spec)

    def update_arm_pose(self, joints7: list[float]) -> None:
        if self._arm3d is None or not self._arm_active:
            return
        if len(joints7) >= 7:
            self._arm3d.set_joint_state(joints7[:7])
        elif len(joints7) == 6:
            self._arm3d.set_joint_state(joints7 + [0.0])

    def set_serial_connection(self, connected: bool, detail: str = "") -> None:
        self._conn_lbl.setText(f"● {detail}" if connected and detail else ("● Connected" if connected else ""))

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
        self.update_arm_pose(joints)

    def set_robot_ok(self, ok: bool) -> None:
        if hasattr(self, "_lbl_ok"):
            self._lbl_ok.setText("Système : OK" if ok else "Système : défaut")

    def set_estop_active(self, active: bool) -> None:
        if hasattr(self, "_lbl_estop"):
            self._lbl_estop.setText("E-STOP : ACTIF" if active else "E-STOP : off")

    def set_trajectory_state(self, text: str) -> None:
        if hasattr(self, "_lbl_traj"):
            self._lbl_traj.setText(f"Programme : {text}")

    @staticmethod
    def speed_percent() -> int:
        return 100

    def set_learning_ui(self, on: bool) -> None:
        if hasattr(self, "_btn_learn"):
            self._btn_learn.blockSignals(True)
            self._btn_learn.setChecked(on)
            self._btn_learn.blockSignals(False)
