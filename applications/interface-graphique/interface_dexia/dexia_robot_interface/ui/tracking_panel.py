"""Modern full-area hand tracking camera panel."""

from __future__ import annotations

import math
import random
from typing import Optional

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QImage,
    QLinearGradient,
    QPainter,
    QPen,
    QPixmap,
    QRadialGradient,
)
from PySide6.QtWidgets import (
    QFrame,
    QGraphicsDropShadowEffect,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QStackedWidget,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.theme import THEME_LIGHT, dexia_logo_pixmap, saved_theme_mode

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None  # type: ignore


class TrackingCameraPlaceholder(QWidget):
    """Fond animé high-tech (glow, particules) + logo DEXIA quand la caméra est indisponible."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._phase = 0.0
        self._particles: list[tuple[float, float, float, float, float]] = []
        self._logo_pm: Optional[QPixmap] = None
        self._line1 = ""
        self._line2 = ""
        self._is_light = saved_theme_mode() == THEME_LIGHT
        self._anim = QTimer(self)
        self._anim.setInterval(32)
        self._anim.timeout.connect(self._tick)
        self.set_message("", "Préparation du flux vidéo…")

    def set_message(self, line1: str, line2: str) -> None:
        self._line1 = line1
        self._line2 = line2
        self.update()

    def set_theme(self, theme_mode: str) -> None:
        self._is_light = str(theme_mode).strip().lower() == THEME_LIGHT
        self.update()

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        if not self._anim.isActive():
            self._anim.start()

    def hideEvent(self, event) -> None:  # noqa: N802
        super().hideEvent(event)
        self._anim.stop()

    def _tick(self) -> None:
        self._phase += 0.04
        self.update()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        rng = random.Random(42)
        self._particles = [
            (
                rng.random(),
                rng.random(),
                0.6 + rng.random() * 1.8,
                0.25 + rng.random() * 0.9,
                rng.random() * math.tau,
            )
            for _ in range(56)
        ]
        self._reload_logo()

    def _reload_logo(self) -> None:
        from PySide6.QtGui import QGuiApplication

        scr = QGuiApplication.primaryScreen()
        dpr = float(scr.devicePixelRatio()) if scr is not None else 1.0
        side = min(self.width(), self.height())
        lh = max(72, min(200, int(side * 0.26)))
        self._logo_pm = dexia_logo_pixmap(lh, device_pixel_ratio=dpr)

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = max(1, self.width()), max(1, self.height())
        rect = self.rect()

        g_bg = QLinearGradient(0.0, 0.0, float(w), float(h))
        if self._is_light:
            g_bg.setColorAt(0.0, QColor(240, 246, 255))
            g_bg.setColorAt(0.45, QColor(230, 239, 255))
            g_bg.setColorAt(1.0, QColor(221, 233, 255))
        else:
            g_bg.setColorAt(0.0, QColor(6, 8, 22))
            g_bg.setColorAt(0.45, QColor(10, 14, 36))
            g_bg.setColorAt(1.0, QColor(4, 6, 16))
        p.fillRect(rect, g_bg)

        cx = w * 0.5 + 10.0 * math.sin(self._phase * 0.55)
        cy = h * 0.42 + 8.0 * math.cos(self._phase * 0.48)
        for i, base_r in enumerate((90.0, 150.0, 220.0, 290.0)):
            pulse = 0.55 + 0.45 * math.sin(self._phase * 0.9 + i * 0.65)
            rad = base_r * (0.92 + 0.08 * math.sin(self._phase * 0.35 + i))
            rg = QRadialGradient(cx, cy, rad)
            a_core = int(28 + 55 * pulse)
            a_mid = int(12 + 22 * pulse)
            if self._is_light:
                rg.setColorAt(0.0, QColor(255, 206, 10, min(110, a_core + 18)))
                rg.setColorAt(0.35, QColor(110, 148, 245, int(a_mid * 0.8)))
                rg.setColorAt(0.72, QColor(140, 170, 235, int(10 * pulse)))
            else:
                rg.setColorAt(0.0, QColor(255, 206, 10, min(160, a_core + 40)))
                rg.setColorAt(0.35, QColor(90, 132, 255, a_mid))
                rg.setColorAt(0.72, QColor(40, 60, 140, int(8 * pulse)))
            rg.setColorAt(1.0, QColor(0, 0, 0, 0))
            p.setBrush(QBrush(rg))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawEllipse(QPointF(cx, cy), rad, rad)

        p.setCompositionMode(QPainter.CompositionMode.CompositionMode_Plus)
        for nx, ny, sz, spd, ph in self._particles:
            ox = math.sin(self._phase * spd + ph) * 14.0
            oy = math.cos(self._phase * (spd * 0.85) + ph * 1.3) * 11.0
            px = nx * w + ox
            py = ny * h + oy + (self._phase * 6.0 * (0.4 + spd * 0.2)) % 24.0 - 12.0
            t = 0.5 + 0.5 * math.sin(self._phase * 1.1 + ph + nx * 5.0)
            col = QColor(140, 170, 245, int(28 + 72 * t)) if self._is_light else QColor(255, 220, 120, int(35 + 90 * t))
            p.setBrush(col)
            p.setPen(Qt.PenStyle.NoPen)
            pr = sz * (1.0 + 0.25 * math.sin(self._phase * 1.4 + ph))
            p.drawEllipse(QPointF(px, py), pr, pr)

        dot = QColor(90, 130, 220, int(16 + 20 * math.sin(self._phase * 2.0))) if self._is_light else QColor(180, 210, 255, int(18 + 22 * math.sin(self._phase * 2.0)))
        for k in range(3):
            bx = w * (0.12 + 0.22 * k) + 30 * math.sin(self._phase * 0.4 + k)
            by = h * 0.78 + 20 * math.cos(self._phase * 0.5 + k * 1.7)
            p.setBrush(dot)
            p.drawEllipse(QPointF(bx, by), 1.2, 1.2)
        p.setCompositionMode(QPainter.CompositionMode.CompositionMode_SourceOver)

        ring_a = int(55 + 45 * math.sin(self._phase * 0.8))
        pen = QPen(QColor(182, 150, 30, ring_a)) if self._is_light else QPen(QColor(255, 206, 10, ring_a))
        pen.setWidthF(1.2)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        r_ring = min(w, h) * 0.22 + 6.0 * math.sin(self._phase * 0.6)
        p.drawEllipse(QPointF(w * 0.5, cy), r_ring, r_ring)

        scale_logo = 1.0 + 0.018 * math.sin(self._phase * 1.05)
        if self._logo_pm is not None and not self._logo_pm.isNull():
            pm = self._logo_pm
            dpr = max(1.0, float(pm.devicePixelRatio()))
            lw = max(1, int(round(pm.width() / dpr)))
            lh = max(1, int(round(pm.height() / dpr)))
            tw, th = int(lw * scale_logo), int(lh * scale_logo)
            x0 = (w - tw) // 2
            y0 = int(cy - th * 0.55)
            p.save()
            p.setOpacity(0.92 + 0.08 * math.sin(self._phase * 0.9))
            p.drawPixmap(x0, y0, tw, th, pm)
            p.restore()
            tag_font = QFont()
            tag_font.setWeight(QFont.Weight.Black)
            tag_font.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 3.0)
            tag_font.setPixelSize(max(12, min(16, w // 38)))
            p.setFont(tag_font)
            tag = "VISION"
            ttw = p.fontMetrics().horizontalAdvance(tag)
            tx = (w - ttw) // 2
            ty = int(cy + min(h, w) * 0.14)
            p.setPen(QColor(255, 206, 10, 55))
            p.drawText(tx + 1, ty + 1, tag)
            p.setPen(QColor(66, 92, 158, 220) if self._is_light else QColor(200, 214, 255, 210))
            p.drawText(tx, ty, tag)
        else:
            glow_font = QFont()
            glow_font.setWeight(QFont.Weight.Black)
            glow_font.setLetterSpacing(QFont.SpacingType.AbsoluteSpacing, 4.0)
            glow_font.setPixelSize(max(18, min(34, w // 22)))
            p.setFont(glow_font)
            word = "DEXIA"
            tw_text = int(p.fontMetrics().horizontalAdvance(word))
            tx = (w - tw_text) // 2
            ty = int(cy + min(h, w) * 0.12)
            for off, alpha in ((3, 18), (2, 35), (0, 0)):
                p.setPen(QColor(255, 206, 10, alpha))
                p.drawText(tx + off, ty + off, word)
            p.setPen(QColor(36, 58, 106, 245) if self._is_light else QColor(253, 255, 252, 245))
            p.drawText(tx, ty, word)

        sub_font = QFont()
        sub_font.setWeight(QFont.Weight.DemiBold)
        sub_font.setPixelSize(max(11, min(14, w // 52)))
        p.setFont(sub_font)
        p.setPen(QColor(62, 94, 160, int(155 + 55 * math.sin(self._phase * 0.7))) if self._is_light else QColor(210, 220, 255, int(160 + 60 * math.sin(self._phase * 0.7))))
        if self._line1:
            p.drawText(rect.adjusted(24, 0, -24, -h // 3), Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignBottom, self._line1)
        p.setPen(QColor(86, 110, 162, 210) if self._is_light else QColor(170, 186, 220, 200))
        if self._line2:
            p.drawText(
                rect.adjusted(28, 0, -28, -h // 5),
                Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignBottom,
                self._line2,
            )


class TrackingHandPanel(QFrame):
    """Immersive camera view for Tracking mode."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("TrackingHandPanel")
        self.setStyleSheet(
            "QFrame#TrackingHandPanel {"
            "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #17203c, stop:0.45 #1f2a4d, stop:1 #121a31);"
            "border: 1px solid rgba(255,255,255,0.11);"
            "border-radius: 22px;"
            "}"
        )
        lay = QVBoxLayout(self)
        lay.setContentsMargins(20, 18, 20, 18)
        lay.setSpacing(14)

        header = QHBoxLayout()
        header.setContentsMargins(0, 0, 0, 0)
        header.setSpacing(10)
        self._title = QLabel("Tracking Hand")
        self._title.setStyleSheet("color:#edf1ff;font-weight:800;font-size:16px;letter-spacing:0.4px;")
        header.addWidget(self._title, 1)
        self._subtitle = QLabel("Caméra (gauche) · suivi 3D et télémétrie à droite")
        self._subtitle.setStyleSheet("color:rgba(237,241,255,0.70);font-weight:500;font-size:12px;")
        header.addWidget(self._subtitle, 0)
        self._live_badge = QLabel("LIVE")
        self._live_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._live_badge.setFixedWidth(56)
        self._live_badge.setStyleSheet(
            "background: rgba(255, 96, 96, 0.16);"
            "color:#ff9c9c;"
            "border:1px solid rgba(255,120,120,0.40);"
            "border-radius:10px;"
            "font-size:11px;font-weight:800;letter-spacing:0.6px;"
            "padding:3px 8px;"
        )
        header.addWidget(self._live_badge, 0)
        lay.addLayout(header)

        self._camera_frame = QFrame()
        self._camera_frame.setObjectName("TrackingCameraFrame")
        self._camera_frame.setStyleSheet(
            "QFrame#TrackingCameraFrame {"
            "background:#0a1025;"
            "border: 1px solid rgba(255, 206, 10, 0.34);"
            "border-radius: 22px;"
            "}"
        )
        glow = QGraphicsDropShadowEffect(self._camera_frame)
        glow.setBlurRadius(56)
        glow.setOffset(0, 0)
        glow.setColor(QColor(255, 206, 10, 48))
        self._camera_frame.setGraphicsEffect(glow)
        cam_l = QVBoxLayout(self._camera_frame)
        cam_l.setContentsMargins(12, 12, 12, 12)
        cam_l.setSpacing(8)

        top_meta = QHBoxLayout()
        top_meta.setContentsMargins(2, 0, 2, 0)
        top_meta.setSpacing(8)
        self._tracking_badge = QLabel("Vision active")
        self._tracking_badge.setStyleSheet(
            "background: rgba(90, 132, 255, 0.20);"
            "color:#d9e4ff;"
            "border:1px solid rgba(126,158,255,0.45);"
            "border-radius:9px;"
            "font-size:11px;font-weight:700;"
            "padding:3px 10px;"
        )
        top_meta.addWidget(self._tracking_badge, 0)
        top_meta.addStretch(1)
        cam_l.addLayout(top_meta)

        self._stack = QStackedWidget()
        self._stack.setStyleSheet("QStackedWidget { background: transparent; border: none; }")

        self._placeholder = TrackingCameraPlaceholder()
        self._placeholder.setMinimumHeight(420)

        self._video = QLabel()
        self._video.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._video.setText("")
        self._video.setStyleSheet(
            f"background:#0c1229;color:#dbe3ff;border-radius:16px;font-size:14px;font-weight:600;"
            f"border: 1px solid rgba(255,206,10,0.12);"
        )
        self._video.setMinimumHeight(420)
        self._video.setMouseTracking(True)

        self._stack.addWidget(self._placeholder)
        self._stack.addWidget(self._video)
        self._stack.setCurrentWidget(self._placeholder)
        cam_l.addWidget(self._stack, 1)
        lay.addWidget(self._camera_frame, 1)
        self._hint = QLabel("Placez votre main au centre de la zone pour un suivi plus stable.")
        self._hint.setStyleSheet("color:rgba(231,236,255,0.72);font-size:12px;font-weight:500;")
        lay.addWidget(self._hint)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._grab_frame)
        self._cap: Optional[object] = None
        self._last_frame_pixmap: Optional[QPixmap] = None
        self._zoom_factor = 1.0
        self._zoom_min = 1.0
        self._zoom_max = 3.0
        self._zoom_step = 0.15

        self._zoom_overlay = QFrame(self._camera_frame)
        self._zoom_overlay.setStyleSheet(
            "background: rgba(9, 15, 35, 0.72);"
            "border: 1px solid rgba(255,255,255,0.12);"
            "border-radius: 11px;"
        )
        zoom_l = QHBoxLayout(self._zoom_overlay)
        zoom_l.setContentsMargins(6, 4, 6, 4)
        zoom_l.setSpacing(4)

        self._btn_zoom_out = QPushButton("−")
        self._btn_zoom_in = QPushButton("+")
        for b in (self._btn_zoom_out, self._btn_zoom_in):
            b.setFixedSize(28, 24)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setStyleSheet(
                "QPushButton {"
                "background: rgba(255,255,255,0.10);"
                "color: #e8eeff;"
                "border: 1px solid rgba(255,255,255,0.15);"
                "border-radius: 7px;"
                "font-size: 14px;"
                "font-weight: 700;"
                "}"
                "QPushButton:hover { background: rgba(255,255,255,0.18); }"
                "QPushButton:pressed { background: rgba(255,255,255,0.24); }"
            )
        self._zoom_label = QLabel("100%")
        self._zoom_label.setStyleSheet("color:#dfe7ff;font-size:11px;font-weight:700;padding:0 4px;")
        self._zoom_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._zoom_label.setMinimumWidth(48)
        zoom_l.addWidget(self._btn_zoom_out)
        zoom_l.addWidget(self._zoom_label)
        zoom_l.addWidget(self._btn_zoom_in)
        self._zoom_overlay.raise_()
        self._btn_zoom_in.clicked.connect(self._zoom_in)
        self._btn_zoom_out.clicked.connect(self._zoom_out)

        self._placeholder.set_message("Vision", "Caméra désactivée dans ce mode.")
        self.apply_theme(saved_theme_mode())
        self._update_stream_chrome()

    def apply_theme(self, mode: str) -> None:
        is_light = str(mode).strip().lower() == THEME_LIGHT
        if is_light:
            panel_style = (
                "QFrame#TrackingHandPanel {"
                "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #eef3ff, stop:0.45 #e6eeff, stop:1 #dde8ff);"
                "border: 1px solid rgba(85,116,186,0.22); border-radius: 22px; }"
            )
            title_style = "color:#233b6f;font-weight:800;font-size:16px;letter-spacing:0.4px;"
            sub_style = "color:rgba(40,66,118,0.75);font-weight:500;font-size:12px;"
            live_style = (
                "background: rgba(255, 96, 96, 0.14); color:#b64949;"
                "border:1px solid rgba(204,86,86,0.32); border-radius:10px;"
                "font-size:11px;font-weight:800;letter-spacing:0.6px; padding:3px 8px;"
            )
            camera_style = (
                "QFrame#TrackingCameraFrame { background:#f2f6ff; border: 1px solid rgba(96,128,200,0.30); border-radius: 22px; }"
            )
            badge_style = (
                "background: rgba(90, 132, 255, 0.16); color:#2a4c92; border:1px solid rgba(106,136,205,0.45);"
                "border-radius:9px; font-size:11px;font-weight:700; padding:3px 10px;"
            )
            video_style = (
                "background:#eff4ff;color:#35538f;border-radius:16px;font-size:14px;font-weight:600;"
                "border: 1px solid rgba(96,128,200,0.20);"
            )
            hint_style = "color:rgba(45,70,120,0.70);font-size:12px;font-weight:500;"
            zoom_overlay_style = "background: rgba(232, 239, 255, 0.86); border: 1px solid rgba(96,128,200,0.25); border-radius: 11px;"
            zoom_btn_style = (
                "QPushButton { background: rgba(36,64,120,0.08); color: #2a4a8a; border: 1px solid rgba(88,118,184,0.26);"
                "border-radius: 7px; font-size: 14px; font-weight: 700; }"
                "QPushButton:hover { background: rgba(36,64,120,0.14); }"
                "QPushButton:pressed { background: rgba(36,64,120,0.20); }"
            )
            zoom_label_style = "color:#2d4f95;font-size:11px;font-weight:700;padding:0 4px;"
        else:
            panel_style = (
                "QFrame#TrackingHandPanel {"
                "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #17203c, stop:0.45 #1f2a4d, stop:1 #121a31);"
                "border: 1px solid rgba(255,255,255,0.11); border-radius: 22px; }"
            )
            title_style = "color:#edf1ff;font-weight:800;font-size:16px;letter-spacing:0.4px;"
            sub_style = "color:rgba(237,241,255,0.70);font-weight:500;font-size:12px;"
            live_style = (
                "background: rgba(255, 96, 96, 0.16); color:#ff9c9c; border:1px solid rgba(255,120,120,0.40);"
                "border-radius:10px; font-size:11px;font-weight:800;letter-spacing:0.6px; padding:3px 8px;"
            )
            camera_style = (
                "QFrame#TrackingCameraFrame { background:#0a1025; border: 1px solid rgba(255, 206, 10, 0.34); border-radius: 22px; }"
            )
            badge_style = (
                "background: rgba(90, 132, 255, 0.20); color:#d9e4ff; border:1px solid rgba(126,158,255,0.45);"
                "border-radius:9px; font-size:11px;font-weight:700; padding:3px 10px;"
            )
            video_style = (
                "background:#0c1229;color:#dbe3ff;border-radius:16px;font-size:14px;font-weight:600;"
                "border: 1px solid rgba(255,206,10,0.12);"
            )
            hint_style = "color:rgba(231,236,255,0.72);font-size:12px;font-weight:500;"
            zoom_overlay_style = "background: rgba(9, 15, 35, 0.72); border: 1px solid rgba(255,255,255,0.12); border-radius: 11px;"
            zoom_btn_style = (
                "QPushButton { background: rgba(255,255,255,0.10); color: #e8eeff; border: 1px solid rgba(255,255,255,0.15);"
                "border-radius: 7px; font-size: 14px; font-weight: 700; }"
                "QPushButton:hover { background: rgba(255,255,255,0.18); }"
                "QPushButton:pressed { background: rgba(255,255,255,0.24); }"
            )
            zoom_label_style = "color:#dfe7ff;font-size:11px;font-weight:700;padding:0 4px;"

        self.setStyleSheet(panel_style)
        self._title.setStyleSheet(title_style)
        self._subtitle.setStyleSheet(sub_style)
        self._live_badge.setStyleSheet(live_style)
        self._camera_frame.setStyleSheet(camera_style)
        self._tracking_badge.setStyleSheet(badge_style)
        self._video.setStyleSheet(video_style)
        self._hint.setStyleSheet(hint_style)
        self._zoom_overlay.setStyleSheet(zoom_overlay_style)
        self._btn_zoom_out.setStyleSheet(zoom_btn_style)
        self._btn_zoom_in.setStyleSheet(zoom_btn_style)
        self._zoom_label.setStyleSheet(zoom_label_style)
        self._placeholder.set_theme(mode)

    def _update_stream_chrome(self) -> None:
        streaming = self._stack.currentWidget() is self._video and self._cap is not None
        self._zoom_overlay.setVisible(streaming)
        self._live_badge.setVisible(streaming)

    def _update_camera_buttons(self) -> None:
        # Boutons caméra supprimés: plus de contrôle d'ouverture/fermeture.
        return

    def _release_camera_only(self) -> None:
        self._timer.stop()
        self._last_frame_pixmap = None
        self._reset_zoom()
        cap = self._cap
        self._cap = None
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
        self._video.clear()
        self._video.setText("")
        self._stack.setCurrentWidget(self._placeholder)

    def start(self) -> None:
        """Entrée en mode tracking : affichage placeholder uniquement (caméra désactivée)."""
        self._release_camera_only()
        self._placeholder.set_message("Vision", "Caméra désactivée dans ce mode.")
        self._update_stream_chrome()
        self._update_camera_buttons()

    def stop(self) -> None:
        """Sortie du mode tracking : libère la caméra."""
        self._release_camera_only()
        self._placeholder.set_message("Caméra arrêtée", "Relancez le mode tracking pour réactiver le flux.")
        self._update_stream_chrome()
        self._update_camera_buttons()

    def _on_activate_camera(self) -> None:
        self._release_camera_only()
        self._placeholder.set_message("Vision", "Caméra désactivée dans ce mode.")
        self._update_stream_chrome()
        self._update_camera_buttons()

    def _on_deactivate_camera(self) -> None:
        self._release_camera_only()
        self._placeholder.set_message("Vision", "Caméra désactivée dans ce mode.")
        self._update_stream_chrome()
        self._update_camera_buttons()

    def _grab_frame(self) -> None:
        if cv2 is None or self._cap is None:
            return
        ok, frame = self._cap.read()
        if not ok or frame is None:
            return
        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = frame.shape
        qimg = QImage(frame.data, w, h, ch * w, QImage.Format.Format_RGB888)
        pm = QPixmap.fromImage(qimg)
        self._last_frame_pixmap = pm
        if self._stack.currentWidget() is not self._video:
            self._stack.setCurrentWidget(self._video)
            self._update_stream_chrome()
        self._set_video_pixmap(pm)

    def _set_video_pixmap(self, pm: QPixmap) -> None:
        if pm.isNull():
            return
        target = self._video.size()
        if target.width() <= 1 or target.height() <= 1:
            self._video.setPixmap(pm)
            return
        expanded = pm.scaled(
            target,
            Qt.AspectRatioMode.KeepAspectRatioByExpanding,
            Qt.TransformationMode.SmoothTransformation,
        )
        crop_w = max(1, int(round(target.width() / self._zoom_factor)))
        crop_h = max(1, int(round(target.height() / self._zoom_factor)))
        crop_w = min(crop_w, expanded.width())
        crop_h = min(crop_h, expanded.height())
        x = max(0, (expanded.width() - crop_w) // 2)
        y = max(0, (expanded.height() - crop_h) // 2)
        cropped = expanded.copy(x, y, crop_w, crop_h)
        final_pm = cropped.scaled(
            target,
            Qt.AspectRatioMode.KeepAspectRatioByExpanding,
            Qt.TransformationMode.SmoothTransformation,
        )
        self._video.setPixmap(final_pm)

    def _zoom_in(self) -> None:
        self._set_zoom(self._zoom_factor + self._zoom_step)

    def _zoom_out(self) -> None:
        self._set_zoom(self._zoom_factor - self._zoom_step)

    def _set_zoom(self, value: float) -> None:
        self._zoom_factor = max(self._zoom_min, min(self._zoom_max, float(value)))
        self._zoom_label.setText(f"{int(round(self._zoom_factor * 100.0))}%")
        if self._last_frame_pixmap is not None and not self._last_frame_pixmap.isNull():
            self._set_video_pixmap(self._last_frame_pixmap)

    def _reset_zoom(self) -> None:
        self._set_zoom(1.0)

    def wheelEvent(self, event) -> None:  # noqa: N802
        delta = event.angleDelta().y()
        if delta > 0:
            self._zoom_in()
        elif delta < 0:
            self._zoom_out()
        event.accept()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._zoom_overlay.adjustSize()
        ox = max(12, self._camera_frame.width() - self._zoom_overlay.width() - 14)
        oy = 12
        self._zoom_overlay.move(ox, oy)
        if self._last_frame_pixmap is not None and not self._last_frame_pixmap.isNull():
            self._set_video_pixmap(self._last_frame_pixmap)
