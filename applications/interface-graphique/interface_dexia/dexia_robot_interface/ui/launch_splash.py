"""Écran d’accueil plein cadre — équivalent visuel d’un overlay (PySide6)."""

from __future__ import annotations

import math
import os
import traceback

from PySide6.QtCore import (
    QEasingCurve,
    QParallelAnimationGroup,
    QPauseAnimation,
    QPoint,
    QPointF,
    QPropertyAnimation,
    QRect,
    QSequentialAnimationGroup,
    Qt,
    QTimer,
    QVariantAnimation,
    Signal,
)
from PySide6.QtGui import QGuiApplication
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QGraphicsOpacityEffect,
    QLabel,
    QMainWindow,
    QWidget,
)

from dexia_robot_interface.ui.splash_arm_widget import SplashDexiaArmWidget

_SPLASH_BG_TOP = "#12162e"
_SPLASH_BG_MID = "#1a1f3a"
_SPLASH_BG_DEEP = "#0c0f1c"
# Bande en bas pour le sous-titre (le bras occupe tout le reste).
_SUBTITLE_STRIP_PX = 56
# Durée totale cible ≈ 5 s (intro + maintien + sortie vers la barre).
_SPLASH_TOTAL_MS = 6400
# Intro + léger rebond (OutBack) sur la zone bras.
_INTRO_MS = 520
_SUBTITLE_FADE_OUT_MS = 240
_EXIT_MOVE_MS = 580
_HOLD_BEFORE_EXIT_MS = max(
    0, _SPLASH_TOTAL_MS - _INTRO_MS - _SUBTITLE_FADE_OUT_MS - _EXIT_MOVE_MS
)
_FAILSAFE_SHOW_BRAND_MS = _SPLASH_TOTAL_MS + 900

# Zoom initial du logo (plus marqué = animation plus lisible)
_INTRO_START_SCALE = 0.82
# Le logo commence seul ; le sous-titre arrive après (ms), puis monte en fondu.
_INTRO_SUB_DELAY_MS = 90
_INTRO_SUB_SLIDE_PX = 14
_INTRO_SUB_IN_MS = min(440, max(260, _INTRO_MS - _INTRO_SUB_DELAY_MS - 35))
# Amplitude de l’arc (px) pendant le vol vers la barre.
_EXIT_ARC_PX = 44.0
# Sous-titre qui remonte légèrement pendant le fondu de sortie
_SUBTITLE_LIFT_PX = 12
# Le fondu de fenêtre ne commence qu’après cette fraction du trajet (0–1).
_EXIT_OPACITY_HOLD = 0.62


def _lerp(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _ease_in_out_cubic(t: float) -> float:
    """0–1 → courbe douce aux extrémités (pour le vol du logo)."""
    t = max(0.0, min(1.0, t))
    if t < 0.5:
        return 4.0 * t * t * t
    u = 2.0 * t - 2.0
    return 1.0 + (u * u * u) / 2.0


def _exit_window_opacity_linear_t(t: float) -> float:
    """Reste à 1.0 puis fondu InCubic sur la fin (t = progression linéaire 0–1)."""
    t = max(0.0, min(1.0, t))
    h = _EXIT_OPACITY_HOLD
    if t <= h:
        return 1.0
    u = (t - h) / (1.0 - h)
    return 1.0 - u * u * u


def _exit_logo_rect(r_start: QRect, r_end: QRect, t: float, arc_px: float) -> QRect:
    """Rect interpolé + arc perpendiculaire à la corde (pic au milieu du trajet)."""
    t = max(0.0, min(1.0, t))
    c0 = QPointF(r_start.center())
    c1 = QPointF(r_end.center())
    chord = c1 - c0
    length = math.hypot(chord.x(), chord.y())
    if length < 1e-3:
        nx, ny = 0.0, -1.0
    else:
        nx, ny = -chord.y() / length, chord.x() / length
    c = c0 + chord * t
    bulge = arc_px * math.sin(math.pi * t)
    c += QPointF(nx * bulge, ny * bulge)
    w = _lerp(float(r_start.width()), float(r_end.width()), t)
    h = _lerp(float(r_start.height()), float(r_end.height()), t)
    x = int(round(c.x() - w / 2.0))
    y = int(round(c.y() - h / 2.0))
    return QRect(x, y, int(round(w)), int(round(h)))


def launch_splash_disabled() -> bool:
    v = os.environ.get("DEXIA_SKIP_LAUNCH_SPLASH", "").strip().lower()
    if v in ("", "0", "false", "no", "off"):
        return False
    return v in {"1", "true", "yes", "on"}


def _safe_show_brand(brand: QLabel) -> None:
    try:
        brand.show()
        brand.update()
    except RuntimeError:
        pass


def _hero_layout(pw: int, ph: int) -> tuple[int, int, int, int]:
    """Rectangle du widget bras : presque plein écran, marges minimes, sous-titre en bas."""
    side = max(8, min(32, int(min(pw, ph) * 0.022)))
    top = max(6, min(24, int(min(pw, ph) * 0.012)))
    lw = max(200, pw - 2 * side)
    inner_h = ph - top - _SUBTITLE_STRIP_PX
    lh = max(220, inner_h - 2)
    x = (pw - lw) // 2
    y = top
    return x, y, lw, lh


class LaunchSplashOverlay(QWidget):
    """Fond #1a1f3a ; animation bras Dexia (pick & place) ; sous-titre avec fondu."""

    animation_finished = Signal()

    def __init__(self, main_window: QMainWindow, brand_logo: QLabel) -> None:
        super().__init__(main_window)
        self._main = main_window
        self._brand = brand_logo
        self.setObjectName("DexiaLaunchSplashOverlay")
        self.setWindowFlags(
            Qt.WindowType.Dialog
            | Qt.WindowType.FramelessWindowHint
            | Qt.WindowType.NoDropShadowWindowHint
            | Qt.WindowType.WindowStaysOnTopHint
        )
        self.setWindowModality(Qt.WindowModality.NonModal)
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setStyleSheet(
            f"QWidget#DexiaLaunchSplashOverlay {{ background-color: {_SPLASH_BG_MID}; }}"
        )
        self._supports_window_opacity = self._detect_window_opacity_support()
        self._set_window_opacity_safe(1.0)

        self._navy = QFrame(self)
        self._navy.setObjectName("DexiaSplashNavy")
        self._navy.setStyleSheet(
            "QFrame#DexiaSplashNavy {"
            f"border: none;"
            f"background: qlineargradient(x1:0, y1:0, x2:1, y2:1,"
            f" stop:0 {_SPLASH_BG_TOP}, stop:0.45 {_SPLASH_BG_MID}, stop:1 {_SPLASH_BG_DEEP});"
            "}"
        )
        self._navy.lower()

        self._panel = QWidget(self)
        self._panel.setStyleSheet("background: transparent;")

        self._arm = SplashDexiaArmWidget(self._panel)
        self._arm.setObjectName("DexiaSplashArm")

        self._subtitle = QLabel("DEXIA ROBOTICS", self._panel)
        self._subtitle.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._subtitle.setStyleSheet(
            "color: rgba(230, 235, 255, 0.92); font-weight: 600; font-size: 14px;"
            "letter-spacing: 0.52em; background: transparent;"
        )
        self._subtitle_fx = QGraphicsOpacityEffect(self._subtitle)
        # Le texte apparaît pendant l’intro (fondu 0 → 1, légèrement décalé vs le logo).
        self._subtitle_fx.setOpacity(0.0)
        self._subtitle.setGraphicsEffect(self._subtitle_fx)

        self.resize_to_window()
        self._apply_manual_layout()

    def _detect_window_opacity_support(self) -> bool:
        """
        Some Qt platform plugins (notably Wayland variants) spam:
        "This plugin does not support setting window opacity".
        """
        force_off = os.environ.get("DEXIA_DISABLE_WINDOW_OPACITY", "").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        if force_off:
            return False
        app = QApplication.instance()
        platform = ""
        try:
            if app is not None:
                platform = str(app.platformName()).lower()
        except Exception:
            platform = ""
        if any(k in platform for k in ("wayland", "offscreen", "minimal", "vnc")):
            return False
        return True

    def _set_window_opacity_safe(self, value: float) -> None:
        if not self._supports_window_opacity:
            return
        try:
            self.setWindowOpacity(float(value))
        except Exception:
            # Disable at first failure to avoid repeated warnings/fallback noise.
            self._supports_window_opacity = False

    def resize_to_window(self) -> None:
        """Couvre tout l’écran physique (pas seulement la taille actuelle de la fenêtre)."""
        screen = self._main.screen() or QGuiApplication.primaryScreen()
        if screen is not None:
            self.setGeometry(screen.geometry())
        elif self._main.isVisible():
            self.setGeometry(self._main.frameGeometry())
        self.raise_()

    def _apply_manual_layout(self) -> None:
        self._navy.setGeometry(0, 0, self.width(), self.height())
        self._panel.setGeometry(0, 0, self.width(), self.height())
        pw = self._panel.width()
        ph = self._panel.height()
        hx, hy, lw, lh = _hero_layout(pw, ph)
        scale = _INTRO_START_SCALE
        rw = max(40, int(lw * scale))
        rh = max(40, int(lh * scale))
        cx = hx + (lw - rw) // 2
        cy = hy + (lh - rh) // 2
        self._arm.setGeometry(cx, cy, rw, rh)
        self._subtitle.setGeometry(0, ph - _SUBTITLE_STRIP_PX, pw, _SUBTITLE_STRIP_PX)
        self._arm.show()
        self._subtitle.show()
        self._subtitle.raise_()

    def _intro_end_rect(self) -> QRect:
        pw = self._panel.width()
        ph = self._panel.height()
        x, y, lw, lh = _hero_layout(pw, ph)
        return QRect(x, y, lw, lh)

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        ow = self.windowHandle()
        mw = self._main.windowHandle()
        if ow is not None and mw is not None and hasattr(ow, "setTransientParent"):
            try:
                ow.setTransientParent(mw)
            except Exception:
                pass

    def _end_rect_in_panel(self) -> QRect:
        g = self._brand.mapToGlobal(QPoint(0, 0))
        tl = self._panel.mapFromGlobal(g)
        return QRect(tl.x(), tl.y(), self._brand.width(), self._brand.height())

    def run_sequence(self) -> None:
        self._apply_manual_layout()
        r0 = self._arm.geometry()
        r1 = self._intro_end_rect()

        # --- Intro : zoom + léger rebond (OutBack) ; sous-titre décalé + glisse vers le haut ---
        intro_geom = QPropertyAnimation(self._arm, b"geometry", self)
        intro_geom.setDuration(_INTRO_MS)
        intro_geom.setStartValue(r0)
        intro_geom.setEndValue(r1)
        intro_geom.setEasingCurve(QEasingCurve(QEasingCurve.Type.OutBack))

        sub_final = self._subtitle.geometry()
        sub_start = QRect(
            sub_final.x(),
            sub_final.y() + _INTRO_SUB_SLIDE_PX,
            sub_final.width(),
            sub_final.height(),
        )
        self._subtitle.setGeometry(sub_start)

        intro_sub_op = QPropertyAnimation(self._subtitle_fx, b"opacity", self)
        intro_sub_op.setDuration(_INTRO_SUB_IN_MS)
        intro_sub_op.setStartValue(0.0)
        intro_sub_op.setEndValue(1.0)
        intro_sub_op.setEasingCurve(QEasingCurve(QEasingCurve.Type.OutCubic))

        intro_sub_geom = QPropertyAnimation(self._subtitle, b"geometry", self)
        intro_sub_geom.setDuration(_INTRO_SUB_IN_MS)
        intro_sub_geom.setStartValue(sub_start)
        intro_sub_geom.setEndValue(sub_final)
        intro_sub_geom.setEasingCurve(QEasingCurve(QEasingCurve.Type.OutCubic))

        intro_sub_motion = QParallelAnimationGroup(self)
        intro_sub_motion.addAnimation(intro_sub_op)
        intro_sub_motion.addAnimation(intro_sub_geom)

        intro_sub_delayed = QSequentialAnimationGroup(self)
        intro_sub_delayed.addAnimation(QPauseAnimation(_INTRO_SUB_DELAY_MS, self))
        intro_sub_delayed.addAnimation(intro_sub_motion)

        intro = QParallelAnimationGroup(self)
        intro.addAnimation(intro_geom)
        intro.addAnimation(intro_sub_delayed)

        pause = QPauseAnimation(_HOLD_BEFORE_EXIT_MS, self)

        # --- Sortie du texte puis vol du logo + fondu fenêtre ---
        sub_out = QPropertyAnimation(self._subtitle_fx, b"opacity", self)
        sub_out.setDuration(_SUBTITLE_FADE_OUT_MS)
        sub_out.setStartValue(1.0)
        sub_out.setEndValue(0.0)
        sub_out.setEasingCurve(QEasingCurve(QEasingCurve.Type.InOutSine))

        sub_lift = QPropertyAnimation(self._subtitle, b"geometry", self)
        sub_lift.setDuration(_SUBTITLE_FADE_OUT_MS)
        sg = self._subtitle.geometry()
        sub_lift.setStartValue(sg)
        sub_lift.setEndValue(
            QRect(sg.x(), sg.y() - _SUBTITLE_LIFT_PX, sg.width(), sg.height())
        )
        sub_lift.setEasingCurve(QEasingCurve(QEasingCurve.Type.OutQuint))

        sub_exit = QParallelAnimationGroup(self)
        sub_exit.addAnimation(sub_out)
        sub_exit.addAnimation(sub_lift)

        r_end = self._end_rect_in_panel()

        move = QVariantAnimation(self)
        move.setDuration(_EXIT_MOVE_MS)
        move.setStartValue(0.0)
        move.setEndValue(1.0)
        # Horloge linéaire : on applique InOutCubic au logo, fondu fenêtre avec « hold » séparé.
        move.setEasingCurve(QEasingCurve(QEasingCurve.Type.Linear))

        def _on_exit_frame(v: object) -> None:
            raw = float(v)
            t_geom = _ease_in_out_cubic(raw)
            self._arm.setGeometry(_exit_logo_rect(r1, r_end, t_geom, _EXIT_ARC_PX))
            self._set_window_opacity_safe(_exit_window_opacity_linear_t(raw))

        move.valueChanged.connect(_on_exit_frame)

        after_sub = QSequentialAnimationGroup(self)
        after_sub.addAnimation(sub_exit)
        after_sub.addAnimation(move)

        self._master = QSequentialAnimationGroup(self)
        self._master.addAnimation(intro)
        self._master.addAnimation(pause)
        self._master.addAnimation(after_sub)

        def _done() -> None:
            _safe_show_brand(self._brand)
            self._set_window_opacity_safe(1.0)
            self.animation_finished.emit()
            self.deleteLater()
            if getattr(self._main, "_dexia_launch_overlay", None) is self:
                self._main._dexia_launch_overlay = None  # noqa: SLF001

        self._master.finished.connect(_done)
        self._master.start()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._navy.setGeometry(0, 0, self.width(), self.height())
        self._panel.setGeometry(0, 0, self.width(), self.height())
        if not hasattr(self, "_master"):
            self._apply_manual_layout()


def schedule_launch_splash(main_window: QMainWindow, brand_logo: QLabel, delay_ms: int = 50) -> None:
    if launch_splash_disabled():
        return

    def _go() -> None:
        if brand_logo.width() < 2 or brand_logo.height() < 2:
            QApplication.processEvents()
        try:
            ov = LaunchSplashOverlay(main_window, brand_logo)
            main_window._dexia_launch_overlay = ov  # noqa: SLF001
            ov.resize_to_window()
            ov.showFullScreen()
            ov.raise_()
            ov.activateWindow()
            QApplication.processEvents()
            ov.run_sequence()
            QTimer.singleShot(_FAILSAFE_SHOW_BRAND_MS, lambda: _safe_show_brand(brand_logo))
        except Exception:
            traceback.print_exc()
            _safe_show_brand(brand_logo)
            if getattr(main_window, "_dexia_launch_overlay", None) is not None:
                main_window._dexia_launch_overlay = None  # noqa: SLF001

    QTimer.singleShot(delay_ms, _go)
