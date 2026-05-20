"""Sélecteur de mode bras + overlay « modes verrouillés » (logo, flou sur le contenu)."""

from __future__ import annotations

import math
from enum import Enum
from pathlib import Path

from PySide6.QtCore import QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QButtonGroup,
    QFrame,
    QGraphicsDropShadowEffect,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.theme import THEME_LIGHT


class ArmControlMode(str, Enum):
    MANUAL = "manual"
    INTELLIGENT = "intelligent"
    TRACKING = "tracking"


# Ordre identique aux ids passés à QButtonGroup.addButton(..., id)
_ARM_MODE_BY_GROUP_ID: tuple[str, str, str] = (
    ArmControlMode.MANUAL.value,
    ArmControlMode.INTELLIGENT.value,
    ArmControlMode.TRACKING.value,
)


class ArmModeSelectorBar(QFrame):
    """Trois boutons exclusifs ; état dérivé de QButtonGroup.checkedId() (stable après debounce)."""

    mode_changed = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ArmModeBar")
        self._last_stable_key: str = ArmControlMode.MANUAL.value
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(10)

        hint = QLabel("Mode du bras")
        hint.setObjectName("ArmModeBarTitle")
        lay.addWidget(hint)

        self._group = QButtonGroup(self)
        self._group.setExclusive(True)
        specs = [
            (ArmControlMode.MANUAL.value, "Mode Manuel"),
            (ArmControlMode.INTELLIGENT.value, "Mode Intelligent"),
            (ArmControlMode.TRACKING.value, "Mode Tracking"),
        ]
        self._buttons: dict[str, QPushButton] = {}
        for i, (key, text) in enumerate(specs):
            b = QPushButton(text)
            b.setObjectName("ArmModeBtn")
            b.setCheckable(True)
            b.setCursor(Qt.CursorShape.PointingHandCursor)
            b.setSizePolicy(QSizePolicy.Policy.MinimumExpanding, QSizePolicy.Policy.Fixed)
            b.setMinimumHeight(40)
            self._group.addButton(b, i)
            lay.addWidget(b, 1)
            self._buttons[key] = b

        self._notify_timer = QTimer(self)
        self._notify_timer.setSingleShot(True)
        self._notify_timer.timeout.connect(self._flush_mode_from_group)
        self._group.buttonToggled.connect(self._schedule_mode_notification)

        self._group.blockSignals(True)
        try:
            self._buttons[ArmControlMode.MANUAL.value].setChecked(True)
        finally:
            self._group.blockSignals(False)

    def _schedule_mode_notification(self) -> None:
        self._notify_timer.stop()
        self._notify_timer.start(0)

    def _repair_group_selection(self) -> None:
        if self._group.checkedId() >= 0:
            return
        self._group.blockSignals(True)
        try:
            self._buttons[self._last_stable_key].setChecked(True)
        finally:
            self._group.blockSignals(False)

    def _flush_mode_from_group(self) -> None:
        self._repair_group_selection()
        bid = self._group.checkedId()
        if bid < 0 or bid >= len(_ARM_MODE_BY_GROUP_ID):
            self._group.blockSignals(True)
            try:
                self._buttons[_ARM_MODE_BY_GROUP_ID[0]].setChecked(True)
            finally:
                self._group.blockSignals(False)
            bid = self._group.checkedId()
        if bid < 0 or bid >= len(_ARM_MODE_BY_GROUP_ID):
            key = self._last_stable_key
        else:
            key = _ARM_MODE_BY_GROUP_ID[bid]
        self._last_stable_key = key
        self.mode_changed.emit(key)

    def resolved_mode_key(self) -> str:
        """Source de vérité : QButtonGroup.checkedId() → clé (pas d’inférence « manual » si rien n’est coché)."""
        self._repair_group_selection()
        bid = self._group.checkedId()
        if 0 <= bid < len(_ARM_MODE_BY_GROUP_ID):
            return _ARM_MODE_BY_GROUP_ID[bid]
        return self._last_stable_key

    def manual_is_checked(self) -> bool:
        """Bouton « Mode Manuel » réellement coché (fiabilise l’UI vs checkedId)."""
        return bool(self._buttons[ArmControlMode.MANUAL.value].isChecked())

    def current_mode(self) -> str:
        return self.resolved_mode_key()

    def set_mode(self, mode: str) -> None:
        b = self._buttons.get(mode)
        if b is None:
            return
        self._group.blockSignals(True)
        try:
            b.setChecked(True)
        finally:
            self._group.blockSignals(False)
        self._schedule_mode_notification()


def _pixmap_from_lock_logo_path(path: Path | None) -> QPixmap | None:
    """Charge le logo (JPEG/PNG) ; QImage en secours si QPixmap échoue (plugins Qt)."""
    if path is None or not path.is_file():
        return None
    pm = QPixmap(str(path))
    if not pm.isNull():
        return pm
    img = QImage(str(path))
    if img.isNull():
        return None
    out = QPixmap.fromImage(img)
    return None if out.isNull() else out


class VoicePulseIndicator(QWidget):
    """Anneaux animés (effet « assistant vocal ») — actif uniquement en mode intelligent."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("VoicePulseIndicator")
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)
        self.setFixedSize(118, 118)
        self._phase = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(48)
        self._timer.timeout.connect(self._on_tick)

    def _on_tick(self) -> None:
        self._phase = (self._phase + 0.11) % (2.0 * math.pi)
        self.update()

    def start_pulse(self) -> None:
        if not self._timer.isActive():
            self._phase = 0.0
            self._timer.start()
        self.update()

    def stop_pulse(self) -> None:
        self._timer.stop()
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        cx = self.width() * 0.5
        cy = self.height() * 0.5
        base_r = min(self.width(), self.height()) * 0.38
        for i in range(3):
            t = self._phase + i * 0.85
            alpha = int(35 + 85 * (0.5 + 0.5 * math.sin(t)))
            spread = 0.62 + 0.12 * math.sin(t * 0.9 + i * 0.4)
            r = base_r * spread * (0.72 + 0.08 * i)
            pen = QPen(QColor(255, 206, 10, min(220, alpha + i * 28)))
            pen.setWidthF(2.2 + 0.6 * i)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QRectF(cx - r, cy - r, 2 * r, 2 * r))
        # centre discret (micro stylisé)
        mic_r = 9.0 + 1.8 * math.sin(self._phase * 1.3)
        p.setPen(QPen(QColor(39, 39, 103, 140), 1.8))
        p.setBrush(QColor(255, 206, 10, int(55 + 45 * math.sin(self._phase))))
        p.drawEllipse(QRectF(cx - mic_r, cy - mic_r, 2 * mic_r, 2 * mic_r))


class VoiceAssistantMotionEffect(QWidget):
    """Effet visuel dynamique type « assistant vocal » : anneaux + barres façon onde audio."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("VoiceAssistantMotionEffect")
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground, True)
        self.setFixedSize(152, 92)
        self._phase = 0.0
        self._timer = QTimer(self)
        self._timer.setInterval(42)
        self._timer.timeout.connect(self._on_tick)

    def _on_tick(self) -> None:
        self._phase = (self._phase + 0.12) % (2.0 * math.pi)
        self.update()

    def start_motion(self) -> None:
        if not self._timer.isActive():
            self._phase = 0.0
            self._timer.start()
        self.update()

    def stop_motion(self) -> None:
        self._timer.stop()
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = float(self.width()), float(self.height())
        cx, cy = w * 0.5, h * 0.52
        base_r = min(w, h) * 0.36
        for i in range(4):
            t = self._phase + i * 0.72
            alpha = int(28 + 70 * (0.5 + 0.5 * math.sin(t)))
            spread = 0.55 + 0.18 * math.sin(t * 0.85 + i * 0.35)
            r = base_r * spread * (0.65 + 0.07 * i)
            pen = QPen(QColor(255, 206, 10, min(230, alpha + i * 22)))
            pen.setWidthF(1.8 + 0.45 * i)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(QRectF(cx - r, cy - r, 2 * r, 2 * r))
        # Barres « niveau son » (motion)
        n_bars = 7
        bw = 5.0
        gap = 4.0
        bx0 = cx - (n_bars * bw + (n_bars - 1) * gap) * 0.5
        for i in range(n_bars):
            t = self._phase * 1.4 + i * 0.55
            bh = 8.0 + 22.0 * (0.5 + 0.5 * math.sin(t)) ** 1.35
            x = bx0 + i * (bw + gap)
            y = cy + 10 - bh * 0.5
            grad_a = int(90 + 110 * (0.5 + 0.5 * math.sin(t + 0.3)))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(255, 206, 10, grad_a))
            p.drawRoundedRect(QRectF(x, y, bw, bh), 2.0, 2.0)
        mic_r = 7.5 + 2.2 * math.sin(self._phase * 1.25)
        p.setPen(QPen(QColor(255, 255, 255, 90), 1.4))
        p.setBrush(QColor(255, 206, 10, int(70 + 55 * math.sin(self._phase * 1.1))))
        p.drawEllipse(QRectF(cx - mic_r, cy - mic_r - 2, 2 * mic_r, 2 * mic_r))


class IntelligentVoiceStrip(QFrame):
    """Bandeau bas : assistant vocal animé + état du processus (mode intelligent)."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("IntelligentVoiceStrip")
        self.hide()
        root = QHBoxLayout(self)
        root.setContentsMargins(16, 10, 20, 10)
        root.setSpacing(16)
        self._motion = VoiceAssistantMotionEffect(self)
        root.addWidget(self._motion, 0, Qt.AlignmentFlag.AlignVCenter)
        text_col = QVBoxLayout()
        text_col.setSpacing(4)
        self._title = QLabel("Assistant vocal")
        self._title.setObjectName("IntelligentVoiceTitle")
        self._subtitle = QLabel("")
        self._subtitle.setObjectName("IntelligentVoiceSubtitle")
        self._subtitle.setWordWrap(True)
        text_col.addWidget(self._title)
        text_col.addWidget(self._subtitle)
        root.addLayout(text_col, 1)
        self._pill = QLabel("")
        self._pill.setObjectName("IntelligentVoicePill")
        self._pill.setMinimumWidth(120)
        self._pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
        root.addWidget(self._pill, 0, Qt.AlignmentFlag.AlignVCenter)
        self._theme_mode = THEME_LIGHT
        self.apply_theme(self._theme_mode)

    def apply_theme(self, theme_mode: str) -> None:
        if theme_mode == THEME_LIGHT:
            self.setStyleSheet(
                """
                #IntelligentVoiceStrip {
                    background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                        stop:0 rgba(255,255,255,0.97), stop:1 rgba(240,244,255,0.98));
                    border-top: 2px solid rgba(255,206,10,0.55);
                }
                #IntelligentVoiceTitle {
                    color: #1a2450;
                    font-size: 18px;
                    font-weight: 900;
                    letter-spacing: 0.04em;
                    background: transparent;
                }
                #IntelligentVoiceSubtitle {
                    color: #3d4d78;
                    font-size: 13px;
                    font-weight: 650;
                    background: transparent;
                }
                #IntelligentVoicePill {
                    color: #1a1a1a;
                    font-size: 12px;
                    font-weight: 800;
                    padding: 8px 14px;
                    border-radius: 999px;
                    background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #ffe066, stop:1 #ffd11a);
                    border: 1px solid rgba(39,39,103,0.18);
                }
                """
            )
        else:
            self.setStyleSheet(
                """
                #IntelligentVoiceStrip {
                    background: qlineargradient(x1:0,y1:0,x2:0,y2:1,
                        stop:0 rgba(22,28,52,0.96), stop:1 rgba(12,16,32,0.98));
                    border-top: 2px solid rgba(255,206,10,0.45);
                }
                #IntelligentVoiceTitle {
                    color: #ffe8a8;
                    font-size: 18px;
                    font-weight: 900;
                    letter-spacing: 0.04em;
                    background: transparent;
                }
                #IntelligentVoiceSubtitle {
                    color: rgba(220,228,255,0.88);
                    font-size: 13px;
                    font-weight: 650;
                    background: transparent;
                }
                #IntelligentVoicePill {
                    color: #121826;
                    font-size: 12px;
                    font-weight: 800;
                    padding: 8px 14px;
                    border-radius: 999px;
                    background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 #ffd11a, stop:1 #ffe066);
                    border: 1px solid rgba(255,206,10,0.5);
                }
                """
            )

    def set_voice_status(self, subtitle: str, pill: str, *, motion_on: bool, error: bool = False) -> None:
        self._subtitle.setText(subtitle)
        self._pill.setText(pill)
        if error:
            self._pill.setStyleSheet(
                "color:#f5f0f0; background:rgba(160,40,40,0.92); border-radius:999px; padding:8px 14px; font-weight:800; border:none;"
            )
        else:
            self._pill.setStyleSheet("")
        if motion_on:
            self._motion.start_motion()
        else:
            self._motion.stop_motion()

    def apply_theme_with_mode(self, theme_mode: str) -> None:
        self._theme_mode = theme_mode
        self.apply_theme(theme_mode)


class ModeLockedOverlay(QWidget):
    """Voile centré : carte vitrée, logo Dexia, titre selon le mode + contexte (intelligent / tracking)."""

    _DEXIA_BLUE = "#272767"
    _DEXIA_AMBER = "#ffce0a"

    def __init__(self, parent: QWidget | None = None, *, logo_path: Path | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("ModeLockedOverlay")
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self._caption_mode_key: str = ArmControlMode.INTELLIGENT.value
        self._theme_mode: str = THEME_LIGHT

        root = QVBoxLayout(self)
        root.setContentsMargins(32, 32, 32, 32)
        root.addStretch(2)

        self._card = QFrame()
        self._card.setObjectName("ModeLockedCard")
        self._card.setSizePolicy(QSizePolicy.Policy.Maximum, QSizePolicy.Policy.Maximum)
        self._card.setMinimumWidth(340)
        self._card.setMaximumWidth(480)

        card_shadow = QGraphicsDropShadowEffect(self._card)
        card_shadow.setBlurRadius(96)
        card_shadow.setOffset(0, 28)
        card_shadow.setColor(QColor(39, 39, 103, 110))
        self._card.setGraphicsEffect(card_shadow)

        card_lay = QVBoxLayout(self._card)
        card_lay.setContentsMargins(32, 32, 32, 32)
        card_lay.setSpacing(0)

        self._logo_frame = QFrame()
        self._logo_frame.setObjectName("ModeLockedLogoFrame")
        lf_lay = QVBoxLayout(self._logo_frame)
        lf_lay.setContentsMargins(20, 22, 20, 22)
        lf_lay.setSpacing(0)

        self._logo = QLabel()
        self._logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._logo.setObjectName("ModeLockedLogo")
        self._logo.setScaledContents(False)
        self._logo.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        self._logo.setMinimumHeight(120)
        self._apply_logo_pixmap(logo_path)

        lf_lay.addWidget(self._logo, alignment=Qt.AlignmentFlag.AlignCenter)
        card_lay.addWidget(self._logo_frame, alignment=Qt.AlignmentFlag.AlignHCenter)
        card_lay.addSpacing(24)

        self._kicker = QLabel("CONTRÔLES MASQUÉS")
        self._kicker.setObjectName("ModeLockedKicker")
        self._kicker.setAlignment(Qt.AlignmentFlag.AlignCenter)
        card_lay.addWidget(self._kicker)
        card_lay.addSpacing(8)

        self._voice_pulse = VoicePulseIndicator(self._card)
        self._voice_pulse.hide()
        card_lay.addWidget(self._voice_pulse, alignment=Qt.AlignmentFlag.AlignHCenter)
        card_lay.addSpacing(10)

        self._accent = QFrame()
        self._accent.setObjectName("ModeLockedAccent")
        self._accent.setFixedHeight(3)
        self._accent.setMaximumWidth(100)
        card_lay.addWidget(self._accent, alignment=Qt.AlignmentFlag.AlignHCenter)
        card_lay.addSpacing(14)

        self._caption = QLabel()
        self._caption.setObjectName("ModeLockedCaption")
        self._caption.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._caption.setTextFormat(Qt.TextFormat.RichText)
        self._refresh_caption()
        card_lay.addWidget(self._caption)

        card_lay.addSpacing(18)
        self._hint_wrap = QFrame()
        self._hint_wrap.setObjectName("ModeLockedHintPill")
        pill_lay = QVBoxLayout(self._hint_wrap)
        pill_lay.setContentsMargins(16, 14, 16, 14)
        pill_lay.setSpacing(0)
        self._hint = QLabel()
        self._hint.setObjectName("ModeLockedHint")
        self._hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._hint.setWordWrap(True)
        self._hint.setMinimumWidth(260)
        pill_lay.addWidget(self._hint)
        card_lay.addWidget(self._hint_wrap)

        root.addWidget(self._card, alignment=Qt.AlignmentFlag.AlignHCenter)
        root.addStretch(3)

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        if self._caption_mode_key == ArmControlMode.INTELLIGENT.value:
            self._voice_pulse.show()
            self._voice_pulse.start_pulse()

    def hideEvent(self, event) -> None:  # noqa: N802
        self._voice_pulse.stop_pulse()
        self._voice_pulse.hide()
        super().hideEvent(event)

    def _apply_logo_pixmap(self, path: Path | None) -> None:
        pm = _pixmap_from_lock_logo_path(path)
        if pm is None:
            self._logo.clear()
            self._logo.setText("DEXIA")
            return
        h = min(280, max(150, int(pm.height() * 0.78)))
        scaled = pm.scaledToHeight(h, Qt.TransformationMode.SmoothTransformation)
        self._logo.setPixmap(scaled)
        self._logo.setText("")

    def refresh_lock_logo(self, path: Path | None) -> None:
        """Recharge le logo depuis le disque (appel à chaque affichage de l’overlay)."""
        self._apply_logo_pixmap(path)

    @staticmethod
    def _caption_html_manual(mode_word_color: str, accent_color: str) -> str:
        return (
            f"<p style='margin:0; line-height:1.2;'>"
            f"<span style='color:{mode_word_color}; font-weight:800; font-size:24px; letter-spacing:0.22em;'>MODE</span>"
            f"<span style='color:{accent_color}; font-weight:900; font-size:30px; letter-spacing:0.08em; "
            f"text-shadow: 0 2px 14px rgba(255,206,10,0.45);'> MANUEL</span>"
            f"</p>"
        )

    @staticmethod
    def _caption_html_intelligent(mode_word_color: str, accent_color: str) -> str:
        return (
            f"<p style='margin:0; line-height:1.15;'>"
            f"<span style='color:{mode_word_color}; font-weight:800; font-size:22px; letter-spacing:0.18em;'>"
            f"ASSISTANT</span>"
            f"<span style='color:{accent_color}; font-weight:900; font-size:28px; letter-spacing:0.1em; "
            f"text-shadow: 0 2px 16px rgba(255,206,10,0.5);'> VOCAL</span>"
            f"</p>"
            f"<p style='margin:8px 0 0 0; line-height:1.3;'>"
            f"<span style='color:{mode_word_color}; font-weight:700; font-size:15px; opacity:0.88;'>"
            f"Mode intelligent</span></p>"
        )

    @staticmethod
    def _caption_html_tracking(mode_word_color: str, accent_color: str) -> str:
        return (
            f"<p style='margin:0; line-height:1.2;'>"
            f"<span style='color:{mode_word_color}; font-weight:800; font-size:24px; letter-spacing:0.22em;'>MODE</span>"
            f"<span style='color:{accent_color}; font-weight:900; font-size:30px; letter-spacing:0.08em; "
            f"text-shadow: 0 2px 14px rgba(255,206,10,0.45);'> TRACKING</span>"
            f"</p>"
        )

    def _refresh_caption(self) -> None:
        c1 = "#eef0fb" if self._theme_mode != THEME_LIGHT else self._DEXIA_BLUE
        amber = self._DEXIA_AMBER
        mk = self._caption_mode_key
        if mk == ArmControlMode.INTELLIGENT.value:
            self._caption.setText(self._caption_html_intelligent(c1, amber))
        elif mk == ArmControlMode.TRACKING.value:
            self._caption.setText(self._caption_html_tracking(c1, amber))
        else:
            self._caption.setText(self._caption_html_manual(c1, amber))

    def sync_caption_for_theme(self, theme_mode: str) -> None:
        """Adapte le contraste du titre au thème (carte sombre en mode dark)."""
        self._theme_mode = theme_mode
        self._refresh_caption()

    def set_locked_mode(self, mode_key: str) -> None:
        self._caption_mode_key = mode_key
        self._refresh_caption()
        if mode_key == ArmControlMode.INTELLIGENT.value:
            self._hint.setText("Mode intelligent en cours — activez « Mode Manuel » ci-dessus pour piloter.")
            self._voice_pulse.show()
            if self.isVisible():
                self._voice_pulse.start_pulse()
        elif mode_key == ArmControlMode.TRACKING.value:
            self._hint.setText("Mode tracking en cours — activez « Mode Manuel » ci-dessus pour piloter.")
            self._voice_pulse.stop_pulse()
            self._voice_pulse.hide()
        else:
            self._hint.clear()
            self._voice_pulse.stop_pulse()
            self._voice_pulse.hide()
