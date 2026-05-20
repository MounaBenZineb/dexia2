"""Login dialog shown before entering the DeXia interface."""

from __future__ import annotations

import re
import math
import random

from PySide6.QtCore import QEvent, QEasingCurve, QPoint, QPropertyAnimation, Qt, QTimer, Signal
from PySide6.QtGui import (
    QColor,
    QGuiApplication,
    QLinearGradient,
    QPainter,
    QPen,
    QPixmap,
    QRadialGradient,
    QTransform,
)
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QGraphicsBlurEffect,
    QGraphicsDropShadowEffect,
    QGraphicsOpacityEffect,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPushButton,
    QSizePolicy,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.theme import (
    DEXIA_AMBER,
    DEXIA_BLUE,
    DEXIA_PORCELAIN,
    LOGO_PATH,
    THEME_LIGHT,
    dexia_logo_pixmap,
    saved_theme_mode,
)
from dexia_robot_interface.routes import user_routes
from dexia_robot_interface.ui.user_settings_panel import get_last_login_email, set_last_login_email


_EMAIL_RE = re.compile(r"^[^@\s]+@[^@\s]+\.[^@\s]+$")


class LoginAmbientBackground(QWidget):
    """Fond animé discret (dégradés, maille, halos) — ne capte pas les clics."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
        self._ph = 0.0
        self._t = QTimer(self)
        self._t.setInterval(42)
        self._t.timeout.connect(self._tick)

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        if not self._t.isActive():
            self._t.start()

    def hideEvent(self, event) -> None:  # noqa: N802
        super().hideEvent(event)
        self._t.stop()

    def _tick(self) -> None:
        self._ph += 0.024
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        w, h = max(1, self.width()), max(1, self.height())
        r = self.rect()
        dark = saved_theme_mode() != THEME_LIGHT

        if dark:
            base = QLinearGradient(0.0, 0.0, float(w), float(h))
            base.setColorAt(0.0, QColor(10, 12, 22))
            base.setColorAt(0.45, QColor(14, 17, 32))
            base.setColorAt(1.0, QColor(8, 10, 18))
            p.fillRect(r, base)

            cx1 = w * (0.22 + 0.04 * math.sin(self._ph * 0.55))
            cy1 = h * (0.18 + 0.03 * math.cos(self._ph * 0.48))
            g1 = QRadialGradient(cx1, cy1, max(w, h) * 0.55)
            g1.setColorAt(0.0, QColor(255, 206, 10, int(22 + 14 * math.sin(self._ph * 0.9))))
            g1.setColorAt(0.45, QColor(70, 90, 180, 14))
            g1.setColorAt(1.0, QColor(0, 0, 0, 0))
            p.fillRect(r, g1)

            cx2 = w * (0.82 + 0.03 * math.cos(self._ph * 0.42))
            cy2 = h * (0.72 + 0.04 * math.sin(self._ph * 0.5))
            g2 = QRadialGradient(cx2, cy2, max(w, h) * 0.42)
            g2.setColorAt(0.0, QColor(120, 150, 255, int(18 + 12 * math.sin(self._ph * 0.7 + 1.0))))
            g2.setColorAt(0.5, QColor(40, 55, 120, 10))
            g2.setColorAt(1.0, QColor(0, 0, 0, 0))
            p.fillRect(r, g2)

            grid_a = int(10 + 8 * math.sin(self._ph * 0.35))
            pen = QPen(QColor(140, 160, 230, grid_a))
            pen.setWidthF(1.0)
            p.setPen(pen)
            step = 48
            off = int((self._ph * 18.0) % step)
            for x in range(-step, w + step, step):
                p.drawLine(x + off, 0, x + off, h)
            for y in range(-step, h + step, step):
                p.drawLine(0, y - off, w, y - off)

            vig = QRadialGradient(w * 0.5, h * 0.48, max(w, h) * 0.72)
            vig.setColorAt(0.0, QColor(0, 0, 0, 0))
            vig.setColorAt(0.65, QColor(0, 0, 0, 0))
            vig.setColorAt(1.0, QColor(0, 0, 0, int(55 + 15 * math.sin(self._ph * 0.25))))
            p.fillRect(r, vig)
        else:
            base = QLinearGradient(0.0, 0.0, float(w), float(h))
            base.setColorAt(0.0, QColor(235, 238, 250))
            base.setColorAt(0.5, QColor(228, 233, 248))
            base.setColorAt(1.0, QColor(218, 226, 245))
            p.fillRect(r, base)
            g1 = QRadialGradient(w * 0.2, h * 0.15, max(w, h) * 0.5)
            g1.setColorAt(0.0, QColor(255, 206, 10, int(35 + 20 * math.sin(self._ph * 0.6))))
            g1.setColorAt(1.0, QColor(255, 255, 255, 0))
            p.fillRect(r, g1)
            pen = QPen(QColor(39, 39, 103, 14))
            pen.setWidthF(1.0)
            p.setPen(pen)
            step = 52
            off = int((self._ph * 14.0) % step)
            for x in range(-step, w + step, step):
                p.drawLine(x + off, 0, x + off, h)


class LoginPage(QWidget):
    """Plein écran connexion — intégrée à la fenêtre principale (pas de popup)."""

    login_succeeded = Signal(str, dict)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("DexiaLoginPage")
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._ambient = LoginAmbientBackground(self)

        self._authenticated_role = "Utilisateur"
        self._authenticated_profile: dict[str, str] = {
            "source": "user",
            "role": "",
            "username": "",
            "email": "",
        }

        root = QVBoxLayout(self)
        root.setContentsMargins(48, 40, 48, 40)
        root.setSpacing(20)
        root.addStretch(1)

        card = QFrame()
        card.setObjectName("LoginCard")
        self._card = card
        card.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Maximum)
        card.setMaximumWidth(920)
        card.setMinimumWidth(720)
        card_lay = QVBoxLayout(card)
        card_lay.setContentsMargins(44, 40, 44, 40)
        card_lay.setSpacing(18)

        card_shadow = QGraphicsDropShadowEffect(card)
        card_shadow.setBlurRadius(46)
        card_shadow.setOffset(0, 16)
        card_shadow.setColor(QColor(39, 39, 103, 80))
        card.setGraphicsEffect(card_shadow)

        top = QHBoxLayout()
        top.setContentsMargins(0, 0, 0, 0)
        top.setSpacing(22)

        _logo_box = 132
        _logo_inner = 118
        logo = QLabel()
        logo.setObjectName("LoginLogo")
        _scr = QGuiApplication.primaryScreen()
        _dpr = float(_scr.devicePixelRatio()) if _scr is not None else 1.0
        # Logo net : charger depuis la source à _logo_inner × DPR (pas la mini 36px barre d’outils).
        pm = dexia_logo_pixmap(_logo_inner, device_pixel_ratio=_dpr)
        if pm is not None and not pm.isNull():
            logo.setPixmap(pm)
        else:
            logo.setText("DEXIA")
        logo.setAlignment(Qt.AlignmentFlag.AlignCenter)
        logo.setFixedSize(_logo_box, _logo_box)

        title = QLabel("DEXIA")
        title.setObjectName("LoginTitle")
        title.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        title.setWordWrap(False)
        title.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        subtitle = QLabel("Connectez-vous pour accéder au studio de pilotage robotique.")
        subtitle.setObjectName("LoginSubtitle")
        subtitle.setWordWrap(True)
        subtitle.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        title_wrap = QVBoxLayout()
        title_wrap.setContentsMargins(0, 2, 0, 0)
        title_wrap.setSpacing(10)
        title_wrap.addWidget(title)
        title_wrap.addWidget(subtitle)
        top.addWidget(logo, 0, Qt.AlignmentFlag.AlignTop)
        top.addLayout(title_wrap, 1)

        self._email = QLineEdit()
        self._email.setPlaceholderText("vous@exemple.com")
        self._email.setObjectName("LoginField")
        self._email.setText(get_last_login_email())

        self._password = QLineEdit()
        self._password.setPlaceholderText("Mot de passe")
        self._password.setEchoMode(QLineEdit.EchoMode.Password)
        self._password.setObjectName("LoginField")
        self._password_toggle = QToolButton()
        self._password_toggle.setObjectName("PasswordToggle")
        self._password_toggle.setCheckable(True)
        self._password_toggle.setText("Afficher")
        self._password_toggle.toggled.connect(self._toggle_password_visibility)

        fields = QGridLayout()
        fields.setContentsMargins(0, 0, 0, 0)
        fields.setHorizontalSpacing(8)
        fields.setVerticalSpacing(8)
        email_lbl = QLabel("Adresse email")
        email_lbl.setObjectName("LoginFieldLabel")
        pass_lbl = QLabel("Mot de passe")
        pass_lbl.setObjectName("LoginFieldLabel")
        fields.addWidget(email_lbl, 0, 0)
        fields.addWidget(self._build_input_row("@", self._email), 1, 0)
        fields.addWidget(pass_lbl, 2, 0)
        fields.addWidget(self._build_input_row("•", self._password, self._password_toggle), 3, 0)

        self._error = QLabel("")
        self._error.setObjectName("LoginError")
        self._error.setVisible(False)

        self._mongo_warn = QLabel("")
        self._mongo_warn.setObjectName("LoginMongoWarn")
        self._mongo_warn.setWordWrap(True)
        self._mongo_warn.setVisible(False)

        self._btn_login = QPushButton("Se connecter")
        self._btn_login.setObjectName("LoginPrimaryButton")
        self._btn_login.setCursor(Qt.CursorShape.PointingHandCursor)
        self._btn_login.clicked.connect(self._on_submit)
        self._btn_login.setDefault(True)

        self._btn_cancel = QPushButton("Quitter")
        self._btn_cancel.setObjectName("LoginSecondaryButton")
        self._btn_cancel.setCursor(Qt.CursorShape.PointingHandCursor)
        self._btn_cancel.clicked.connect(QApplication.quit)

        actions = QHBoxLayout()
        actions.setSpacing(14)
        actions.addWidget(self._btn_cancel, 1)
        actions.addWidget(self._btn_login, 1)

        card_lay.addLayout(top)
        card_lay.addSpacing(10)
        card_lay.addLayout(fields)
        card_lay.addWidget(self._mongo_warn)
        card_lay.addWidget(self._error)
        card_lay.addSpacing(6)
        card_lay.addLayout(actions)

        root.addWidget(card, alignment=Qt.AlignmentFlag.AlignHCenter)
        root.addStretch(1)
        self._floating_logos: list[dict[str, object]] = []
        self._bg_phase = 0.0
        self._bg_frame = 0
        self._rng = random.Random(42)
        self._loading = False
        self._loading_dots = 0
        self._build_floating_background()
        self._email.returnPressed.connect(self._on_submit)
        self._password.returnPressed.connect(self._on_submit)
        self._apply_styles()
        self._install_intro_animation()
        self._bg_anim_timer = QTimer(self)
        self._bg_anim_timer.timeout.connect(self._update_floating_background)
        self._bg_anim_timer.start(40)
        self._loading_anim_timer = QTimer(self)
        self._loading_anim_timer.timeout.connect(self._tick_loading_label)
        self._loading_anim_timer.setInterval(120)
        self._spinner_frames = ("◐", "◓", "◑", "◒")
        self._spinner_idx = 0
        self._email.installEventFilter(self)
        self._password.installEventFilter(self)
        self._ambient.setGeometry(self.rect())
        self._restack_login_layers()
        if not user_routes.is_auth_backend_configured():
            self._mongo_warn.setText(
                "Authentification : définissez la variable d'environnement DEXIA_MONGODB_URI "
                "(URI MongoDB Atlas), puis relancez l'application."
            )
            self._mongo_warn.setVisible(True)

    def _build_input_row(self, icon_text: str, line_edit: QLineEdit, trailing: QWidget | None = None) -> QFrame:
        row = QFrame()
        row.setObjectName("LoginInputRow")
        lay = QHBoxLayout(row)
        lay.setContentsMargins(10, 0, 8, 0)
        lay.setSpacing(8)
        icon = QLabel(icon_text)
        icon.setObjectName("LoginFieldIcon")
        icon.setFixedWidth(16)
        lay.addWidget(icon, 0)
        lay.addWidget(line_edit, 1)
        if trailing is not None:
            lay.addWidget(trailing, 0)
        return row

    def _restack_login_layers(self) -> None:
        """Fond animé en dessous, logos au milieu, carte au sommet (lisibilité)."""
        self._ambient.lower()
        for _it in self._floating_logos:
            _lw = _it.get("label")
            if isinstance(_lw, QWidget):
                _lw.stackUnder(self._card)
        self._card.raise_()

    def _apply_styles(self) -> None:
        is_light = saved_theme_mode() == THEME_LIGHT
        if is_light:
            page_bg = "#e6eaf7"
            card_bg = "rgba(253,255,252,0.94)"
            card_border = "rgba(39,39,103,0.22)"
            title_color = DEXIA_BLUE
            subtitle_color = "rgba(33,33,33,0.72)"
            label_color = "rgba(39,39,103,0.84)"
            input_bg = "rgba(255,255,255,0.86)"
            input_border = "rgba(39,39,103,0.22)"
            input_focus_bg = "rgba(255,206,10,0.12)"
            icon_color = "rgba(39,39,103,0.72)"
            text_color = "#212121"
            sec_btn_bg = "rgba(39,39,103,0.08)"
            sec_btn_hover = "rgba(39,39,103,0.14)"
            sec_btn_border = "rgba(39,39,103,0.20)"
            toggle_bg = "rgba(39,39,103,0.06)"
            toggle_hover = "rgba(39,39,103,0.12)"
            mongo_warn_fg = "#5a4a10"
            mongo_warn_bg = "rgba(255,206,10,0.18)"
            mongo_warn_bd = "rgba(200,160,0,0.45)"
        else:
            # Fond détaillé géré par LoginAmbientBackground ; base plate pour cohérence.
            page_bg = "#0e1018"
            card_bg = "rgba(20,26,44,0.92)"
            card_border = "rgba(175,190,255,0.32)"
            title_color = "#e9eeff"
            subtitle_color = "rgba(221,229,255,0.76)"
            label_color = "rgba(206,216,255,0.92)"
            input_bg = "rgba(20,26,43,0.88)"
            input_border = "rgba(154,171,255,0.30)"
            input_focus_bg = "rgba(255,206,10,0.12)"
            icon_color = "rgba(206,216,255,0.86)"
            text_color = "#f4f7ff"
            sec_btn_bg = "rgba(154,171,255,0.14)"
            sec_btn_hover = "rgba(154,171,255,0.22)"
            sec_btn_border = "rgba(154,171,255,0.36)"
            toggle_bg = "rgba(154,171,255,0.15)"
            toggle_hover = "rgba(154,171,255,0.24)"
            mongo_warn_fg = "#ffe8a8"
            mongo_warn_bg = "rgba(255,206,10,0.12)"
            mongo_warn_bd = "rgba(255,206,10,0.35)"

        self.setStyleSheet(
            f"""
            QWidget#DexiaLoginPage {{
                background: {page_bg};
            }}
            #LoginCard {{
                background: {card_bg};
                border: 1px solid {card_border};
                border-radius: 24px;
            }}
            #LoginLogo {{
                background: rgba(255,255,255,0.08);
                border: 1px solid rgba(165,180,255,0.24);
                border-radius: 20px;
            }}
            #LoginTitle {{
                color: {title_color};
                font-size: 56px;
                font-weight: 900;
                letter-spacing: 1.5px;
                background: transparent;
            }}
            #LoginSubtitle {{
                color: {subtitle_color};
                font-size: 17px;
                font-weight: 600;
                line-height: 1.45;
                background: transparent;
            }}
            #LoginFieldLabel {{
                color: {label_color};
                font-size: 18px;
                font-weight: 700;
                padding-left: 2px;
                background: transparent;
            }}
            #LoginField {{
                min-height: 58px;
                border-radius: 11px;
                border: none;
                padding: 0 4px;
                background: transparent;
                color: {text_color};
                font-size: 20px;
            }}
            #LoginInputRow {{
                min-height: 62px;
                border-radius: 16px;
                border: 1px solid {input_border};
                background: {input_bg};
            }}
            #LoginInputRow:focus-within {{
                border: 1px solid {DEXIA_AMBER};
                background: {input_focus_bg};
            }}
            #LoginFieldIcon {{
                color: {icon_color};
                font-size: 20px;
                font-weight: 800;
                background: transparent;
            }}
            #PasswordToggle {{
                border: 1px solid {input_border};
                background: {toggle_bg};
                color: {title_color};
                border-radius: 10px;
                padding: 7px 12px;
                font-size: 16px;
                font-weight: 700;
            }}
            #PasswordToggle:hover {{
                background: {toggle_hover};
            }}
            #PasswordToggle:checked {{
                background: rgba(255,206,10,0.24);
                border-color: rgba(255,206,10,0.54);
            }}
            #LoginError {{
                color: #8f1e1e;
                font-size: 16px;
                font-weight: 650;
                padding: 8px 11px;
                background: rgba(179,38,30,0.10);
                border: 1px solid rgba(179,38,30,0.22);
                border-radius: 11px;
            }}
            #LoginMongoWarn {{
                color: {mongo_warn_fg};
                font-size: 15px;
                font-weight: 650;
                padding: 8px 11px;
                background: {mongo_warn_bg};
                border: 1px solid {mongo_warn_bd};
                border-radius: 11px;
            }}
            #LoginPrimaryButton {{
                min-height: 58px;
                border-radius: 16px;
                border: 1px solid rgba(39,39,103,0.38);
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #ffe45d, stop:1 #f7c600);
                color: #202020;
                font-size: 20px;
                font-weight: 800;
            }}
            #LoginPrimaryButton:hover {{
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #ffe97a, stop:1 #ffcf1f);
            }}
            #LoginPrimaryButton:pressed {{
                background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #ffd83f, stop:1 #e8b300);
            }}
            #LoginPrimaryButton:disabled {{
                background: rgba(255,206,10,0.45);
                color: rgba(32,32,32,0.6);
            }}
            #LoginSecondaryButton {{
                min-height: 58px;
                border-radius: 16px;
                border: 1px solid {sec_btn_border};
                background: {sec_btn_bg};
                color: {title_color};
                font-size: 20px;
                font-weight: 700;
            }}
            #LoginSecondaryButton:hover {{
                background: {sec_btn_hover};
            }}
            """
        )

    @staticmethod
    def _logo_with_alpha(base: QPixmap, size: int, alpha: float) -> QPixmap:
        scaled = base.scaled(size, size, Qt.AspectRatioMode.KeepAspectRatio, Qt.TransformationMode.SmoothTransformation)
        out = QPixmap(scaled.size())
        out.fill(Qt.GlobalColor.transparent)
        p = QPainter(out)
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
        p.setOpacity(max(0.0, min(1.0, alpha)))
        p.drawPixmap(0, 0, scaled)
        p.end()
        return out

    @staticmethod
    def _rotate_pixmap(pm: QPixmap, angle_deg: float) -> QPixmap:
        if pm.isNull():
            return pm
        tr = QTransform()
        tr.rotate(angle_deg)
        return pm.transformed(tr, Qt.TransformationMode.SmoothTransformation)

    def _pick_xy_avoid_center(self) -> tuple[float, float]:
        """Écarte les logos de la zone centrale (carte) pour lisibilité + composition périphérique."""
        for _ in range(48):
            rx = self._rng.uniform(0.02, 0.98)
            ry = self._rng.uniform(0.03, 0.97)
            dx = (rx - 0.5) / 0.30
            dy = (ry - 0.46) / 0.36
            if (dx * dx + dy * dy) >= 1.0:
                return rx, ry
        return self._rng.uniform(0.02, 0.15), self._rng.uniform(0.05, 0.25)

    def _pick_xy_annulus(self) -> tuple[float, float]:
        """Points sur un anneau autour de la carte (répartition homogène sur le pourtour)."""
        cx, cy = 0.5, 0.46
        ax, ay = 0.30, 0.36
        for _ in range(56):
            theta = self._rng.uniform(0.0, 2.0 * math.pi)
            # R > 1 : hors de l’ellipse d’exclusion ; tirage biaisé vers l’extérieur pour couvrir les bords.
            u = self._rng.uniform(0.0, 1.0)
            rho = 1.06 + (u**0.55) * 0.62
            rx = cx + rho * ax * math.cos(theta)
            ry = cy + rho * ay * math.sin(theta)
            if 0.02 <= rx <= 0.98 and 0.03 <= ry <= 0.97:
                return rx, ry
        return self._pick_xy_avoid_center()

    def _pick_xy_distributed(self, placed: list[tuple[float, float]], min_d: float = 0.048) -> tuple[float, float]:
        """Répartit les logos sans les coller les uns aux autres."""
        for _ in range(96):
            rx, ry = (
                self._pick_xy_annulus()
                if self._rng.random() < 0.72
                else self._pick_xy_avoid_center()
            )
            ok = True
            for ox, oy in placed:
                if (rx - ox) * (rx - ox) + (ry - oy) * (ry - oy) < min_d * min_d:
                    ok = False
                    break
            if ok:
                return rx, ry
        return self._pick_xy_annulus()

    def _build_floating_background(self) -> None:
        src = QPixmap(str(LOGO_PATH))
        if src.isNull():
            return
        self._floating_logos.clear()
        count = 40
        placed: list[tuple[float, float]] = []
        for idx in range(count):
            depth = self._rng.uniform(0.0, 1.0)
            size = int(round(20 + (1.0 - depth) * 44))
            alpha = 0.15 + (1.0 - depth) * 0.28
            rx, ry = self._pick_xy_distributed(placed, min_d=0.045)
            placed.append((rx, ry))
            speed = 0.26 + (1.0 - depth) * 0.62
            angle = self._rng.uniform(0.0, 360.0)
            rot_speed = self._rng.uniform(-0.28, 0.28) * (0.5 + (1.0 - depth) * 0.55)
            drift_x = self._rng.uniform(-0.85, 0.85) * speed
            drift_y = self._rng.uniform(-0.85, 0.85) * speed
            if abs(drift_x) < 0.10:
                drift_x = 0.10 if drift_x >= 0 else -0.10
            if abs(drift_y) < 0.10:
                drift_y = 0.10 if drift_y >= 0 else -0.10
            amp = 5.0 + (1.0 - depth) * 14.0

            lab = QLabel(self)
            lab.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, True)
            lab.setStyleSheet("background: transparent;")
            base_pm = self._logo_with_alpha(src, size, alpha)
            pm = self._rotate_pixmap(base_pm, angle)
            lab.setPixmap(pm)
            lab.resize(pm.size())
            if depth > 0.52:
                blur_fx = QGraphicsBlurEffect(lab)
                blur_fx.setBlurRadius(1.4 + depth * 4.2)
                lab.setGraphicsEffect(blur_fx)
            else:
                lab.setGraphicsEffect(None)
            self._floating_logos.append(
                {
                    "label": lab,
                    "base_pm": base_pm,
                    "x": rx,
                    "y": ry,
                    "vx": drift_x / 820.0,
                    "vy": drift_y / 820.0,
                    "angle": angle,
                    "rot_speed": rot_speed,
                    "amp": amp,
                    "phase": idx * 0.57,
                    "depth": depth,
                }
            )
        self._update_floating_background()
        self._restack_login_layers()

    def _update_floating_background(self) -> None:
        if not self._floating_logos:
            return
        self._bg_phase += 0.034
        self._bg_frame += 1
        w = max(1, self.width())
        h = max(1, self.height())
        do_rotate = self._bg_frame % 2 == 0
        for item in self._floating_logos:
            lab = item["label"]
            if not isinstance(lab, QLabel):
                continue
            item["x"] = float(item["x"]) + float(item["vx"])
            item["y"] = float(item["y"]) + float(item["vy"])
            x = float(item["x"])
            y = float(item["y"])
            if x < -0.08:
                x = 1.08
            elif x > 1.08:
                x = -0.08
            if y < -0.08:
                y = 1.08
            elif y > 1.08:
                y = -0.08
            item["x"] = x
            item["y"] = y

            amp = float(item["amp"])
            ph = float(item["phase"])
            depth = float(item["depth"])
            item["angle"] = float(item["angle"]) + float(item["rot_speed"])
            base_pm = item["base_pm"]
            if do_rotate and isinstance(base_pm, QPixmap):
                pm = self._rotate_pixmap(base_pm, float(item["angle"]))
                if not pm.isNull():
                    lab.setPixmap(pm)
                    lab.resize(pm.size())
            lw = lab.width()
            lh = lab.height()
            cx = int(x * w - lw / 2)
            cy = int(y * h - lh / 2)
            parallax = 0.5 + (1.0 - depth) * 0.85
            sdx = int(math.sin(self._bg_phase + ph) * amp * parallax)
            sdy = int(math.cos(self._bg_phase * 0.82 + ph * 1.12) * amp * parallax)
            lab.move(cx + sdx, cy + sdy)
        self._card.raise_()

    def _install_intro_animation(self) -> None:
        # Apply fade to the card only (top-level dialog opacity effects can
        # render blank on some Linux/Wayland setups).
        fade = QGraphicsOpacityEffect(self._card)
        fade.setOpacity(0.0)
        self._card.setGraphicsEffect(fade)
        anim = QPropertyAnimation(fade, b"opacity", self)
        anim.setDuration(240)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        anim.start()
        self._intro_anim = anim
        slide = QPropertyAnimation(self._card, b"pos", self)
        slide.setDuration(330)
        slide.setEasingCurve(QEasingCurve.Type.OutCubic)
        end_pos = self._card.pos()
        slide.setStartValue(end_pos + QPoint(0, 20))
        slide.setEndValue(end_pos)
        QTimer.singleShot(0, slide.start)
        self._slide_anim = slide

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        if hasattr(self, "_ambient"):
            self._ambient.setGeometry(self.rect())
            self._restack_login_layers()
        self._update_floating_background()

    def eventFilter(self, obj, event):  # noqa: N802
        if obj in (self._email, self._password):
            if event.type() in (QEvent.Type.FocusIn, QEvent.Type.FocusOut):
                row = obj.parentWidget()
                if row is not None:
                    row.style().unpolish(row)
                    row.style().polish(row)
                    row.update()
        return super().eventFilter(obj, event)

    def _set_error(self, msg: str) -> None:
        self._error.setText(msg)
        self._error.setVisible(bool(msg))

    def _toggle_password_visibility(self, checked: bool) -> None:
        self._password.setEchoMode(QLineEdit.EchoMode.Normal if checked else QLineEdit.EchoMode.Password)
        self._password_toggle.setText("Masquer" if checked else "Afficher")

    def _set_loading_state(self, enabled: bool) -> None:
        self._loading = enabled
        self._email.setEnabled(not enabled)
        self._password.setEnabled(not enabled)
        self._btn_cancel.setEnabled(not enabled)
        self._password_toggle.setEnabled(not enabled)
        self._btn_login.setEnabled(not enabled)
        if enabled:
            self._loading_dots = 0
            self._btn_login.setText("Connexion")
            self._loading_anim_timer.start(180)
        else:
            self._loading_anim_timer.stop()
            self._btn_login.setText("Se connecter")

    def _tick_loading_label(self) -> None:
        if not self._loading:
            return
        self._loading_dots = (self._loading_dots + 1) % 4
        self._spinner_idx = (self._spinner_idx + 1) % len(self._spinner_frames)
        spinner = self._spinner_frames[self._spinner_idx]
        self._btn_login.setText(f"{spinner} Connexion" + "." * self._loading_dots)

    def _on_submit(self) -> None:
        if self._loading:
            return
        self._set_error("")
        self._set_loading_state(True)
        QTimer.singleShot(650, self._complete_submit)

    def _complete_submit(self) -> None:
        email = self._email.text().strip().lower()
        password = self._password.text()
        if not email or not password:
            self._set_loading_state(False)
            self._set_error("Veuillez remplir l'email et le mot de passe.")
            return
        if _EMAIL_RE.match(email) is None:
            self._set_loading_state(False)
            self._set_error("Format d'email invalide.")
            return
        if not user_routes.is_auth_backend_configured():
            self._set_loading_state(False)
            self._set_error("MongoDB non configuré. Définissez DEXIA_MONGODB_URI.")
            return
        profile = user_routes.verify_login(email, password)
        if profile is None:
            self._set_loading_state(False)
            self._set_error("Informations incorrectes. Veuillez réessayer.")
            return
        set_last_login_email(email)
        self._authenticated_role = str(profile.get("role", "Utilisateur"))
        self._authenticated_profile = dict(profile)
        self._set_loading_state(False)
        self._set_error("")
        self.login_succeeded.emit(self.authenticated_role(), self.authenticated_profile())

    def authenticated_role(self) -> str:
        role = str(self._authenticated_role or "Utilisateur").strip().lower()
        return "Admin" if role == "admin" else "Utilisateur"

    def authenticated_profile(self) -> dict[str, str]:
        return dict(self._authenticated_profile)

