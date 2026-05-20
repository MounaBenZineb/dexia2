"""Barre d’outils DeXia — version épurée (actions essentielles)."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QAction, QMouseEvent
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMenu,
    QPushButton,
    QSizePolicy,
    QSpacerItem,
    QToolButton,
    QWidget,
)

from dexia_robot_interface.ui.theme import THEME_DARK, THEME_LIGHT, dexia_toolbar_logo_pixmap


class TopToolbar(QFrame):
    new_clicked = Signal()
    save_clicked = Signal()
    load_clicked = Signal()
    run_clicked = Signal()
    theme_changed = Signal(str)
    disconnect_requested = Signal()
    refresh_ports_requested = Signal()
    user_settings_clicked = Signal()
    window_minimize_clicked = Signal()
    window_toggle_max_clicked = Signal()
    window_close_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("TopToolbar")
        self._theme_mode = THEME_DARK
        self._conn_connected = False
        self._conn_status_full = "Non connecté"
        self._build()

    @staticmethod
    def _menu_button(text: str) -> QToolButton:
        btn = QToolButton()
        btn.setObjectName("ToolbarMenuBtn")
        btn.setText(text)
        btn.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)
        btn.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        btn.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        return btn

    @staticmethod
    def _icon_button(text: str, name: str, tip: str) -> QPushButton:
        btn = QPushButton(text)
        btn.setObjectName(name)
        btn.setToolTip(tip)
        btn.setFixedSize(30, 30)
        btn.setCursor(Qt.CursorShape.PointingHandCursor)
        return btn

    def _build(self) -> None:
        root = QHBoxLayout(self)
        root.setContentsMargins(8, 4, 8, 4)
        root.setSpacing(6)

        logo = QLabel()
        logo.setObjectName("BrandLogo")
        app = QApplication.instance()
        dpr = float(app.devicePixelRatio()) if app is not None else 1.0
        pix = dexia_toolbar_logo_pixmap(device_pixel_ratio=dpr)
        if pix is not None:
            logo.setPixmap(pix)
        else:
            logo.setText("DEXIA")
        self._brand_logo = logo
        root.addWidget(logo)

        brand = QLabel("DeXia")
        brand.setObjectName("BrandWordmark")
        tag = QLabel("ROBOTICS STUDIO")
        tag.setObjectName("BrandTagline")
        root.addWidget(brand)
        root.addWidget(tag)

        root.addItem(QSpacerItem(12, 8, QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Minimum))

        self._btn_file = self._menu_button("Fichier")
        file_menu = QMenu(self._btn_file)
        file_menu.setObjectName("ToolbarDropdownMenu")
        for label, sig in (("Nouveau", self.new_clicked), ("Enregistrer", self.save_clicked), ("Ouvrir", self.load_clicked)):
            act = QAction(label, self)
            act.triggered.connect(sig.emit)
            file_menu.addAction(act)
        file_menu.addSeparator()
        for mode, label in ((THEME_DARK, "Thème sombre"), (THEME_LIGHT, "Thème clair")):
            act = QAction(label, self)

            def _make_theme_applier(m: str):
                return lambda _checked=False: self.set_theme_mode(m, emit=True)

            act.triggered.connect(_make_theme_applier(mode))
            file_menu.addAction(act)
        self._btn_file.setMenu(file_menu)
        root.addWidget(self._btn_file)

        root.addItem(QSpacerItem(20, 8, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum))

        self._btn_user = QPushButton("👤 Compte")
        self._btn_user.setObjectName("ThemeToggleBtn")
        self._btn_user.setFixedHeight(30)
        self._btn_user.setCursor(Qt.CursorShape.PointingHandCursor)
        self._btn_user.clicked.connect(self.user_settings_clicked.emit)
        root.addWidget(self._btn_user)

        root.addItem(QSpacerItem(8, 8, QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Minimum))

        self._btn_theme = QPushButton("🌙")
        self._btn_theme.setObjectName("ThemeToggleBtn")
        self._btn_theme.setFixedHeight(30)
        self._btn_theme.setCursor(Qt.CursorShape.PointingHandCursor)
        self._btn_theme.clicked.connect(self._toggle_theme_mode)
        root.addWidget(self._btn_theme)

        root.addItem(QSpacerItem(8, 8, QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Minimum))

        self._btn_conn = self._menu_button("● Non connecté")
        self._btn_conn.setObjectName("ConnStatusMenuBtn")
        self._menu_conn = QMenu(self._btn_conn)
        self._menu_conn.setObjectName("ToolbarDropdownMenu")
        self._menu_conn.aboutToShow.connect(self._populate_conn_menu)
        self._btn_conn.setMenu(self._menu_conn)
        root.addWidget(self._btn_conn)

        root.addItem(QSpacerItem(8, 8, QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Minimum))

        self._chrome_min = QPushButton("−")
        self._chrome_max = QPushButton("□")
        self._chrome_close = QPushButton("✕")
        self._chrome_min.setObjectName("WindowChromeMinBtn")
        self._chrome_max.setObjectName("WindowChromeMaxBtn")
        self._chrome_close.setObjectName("WindowChromeCloseBtn")
        for b in (self._chrome_min, self._chrome_max, self._chrome_close):
            b.setFixedSize(28, 28)
        self._chrome_min.clicked.connect(self.window_minimize_clicked.emit)
        self._chrome_max.clicked.connect(self.window_toggle_max_clicked.emit)
        self._chrome_close.clicked.connect(self.window_close_clicked.emit)
        root.addWidget(self._chrome_min)
        root.addWidget(self._chrome_max)
        root.addWidget(self._chrome_close)

    def _populate_conn_menu(self) -> None:
        self._menu_conn.clear()
        t = QAction(self._conn_status_full, self)
        t.setEnabled(False)
        self._menu_conn.addAction(t)
        self._menu_conn.addSeparator()
        if self._conn_connected:
            self._menu_conn.addAction("Déconnecter").triggered.connect(self.disconnect_requested.emit)
        self._menu_conn.addAction("Actualiser les ports").triggered.connect(self.refresh_ports_requested.emit)

    def set_theme_mode(self, mode: str, *, emit: bool = False) -> None:
        self._theme_mode = THEME_LIGHT if mode == THEME_LIGHT else THEME_DARK
        is_light = self._theme_mode == THEME_LIGHT
        self._btn_theme.setText("☀ Clair" if is_light else "🌙 Sombre")
        self._btn_theme.setToolTip("Basculer vers thème sombre" if is_light else "Basculer vers thème clair")
        self._btn_theme.setProperty("mode", self._theme_mode)
        self.style().unpolish(self._btn_theme)
        self.style().polish(self._btn_theme)
        if emit:
            self.theme_changed.emit(self._theme_mode)

    def _toggle_theme_mode(self) -> None:
        nxt = THEME_DARK if self._theme_mode == THEME_LIGHT else THEME_LIGHT
        self.set_theme_mode(nxt, emit=True)

    @staticmethod
    def save_mode() -> str:
        return "joints"

    @staticmethod
    def angle_unit() -> str:
        return "rad"

    @staticmethod
    def language_code() -> str:
        return "fr"

    def brand_logo_label(self) -> QLabel:
        return self._brand_logo

    def sync_window_chrome_state(self, maximized_or_fullscreen: bool) -> None:
        self._chrome_max.setText("❐" if maximized_or_fullscreen else "□")

    def set_operational_controls_enabled(self, enabled: bool) -> None:
        """Désactive pilotage / fichier / connexion."""
        self._btn_file.setEnabled(enabled)
        self._btn_conn.setEnabled(enabled)
        self._btn_user.setEnabled(True)

    def set_connection_status(self, text: str, connected: bool) -> None:
        self._conn_status_full = text
        self._conn_connected = connected
        self._btn_conn.setText(f"● {text if len(text) <= 26 else text[:23] + '…'}")
        self._btn_conn.setToolTip(text)
        self._btn_conn.setProperty("state", "on" if connected else "off")
        self.style().unpolish(self._btn_conn)
        self.style().polish(self._btn_conn)

    @staticmethod
    def _draggable_target(hit: QWidget | None) -> bool:
        w = hit
        while w is not None:
            if isinstance(w, (QPushButton, QToolButton, QMenu)):
                return False
            w = w.parentWidget()
        return True

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton and self._draggable_target(
            self.childAt(event.position().toPoint())
        ):
            win = self.window()
            wh = win.windowHandle() if win is not None else None
            if wh is not None:
                wh.startSystemMove()
        super().mousePressEvent(event)
