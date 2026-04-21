"""Barre supérieure DeXia — logo, menus RAD / langue / connexion (style studio)."""

from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QAction, QColor, QCursor, QMouseEvent, QPalette
from PySide6.QtWidgets import (
    QApplication,
    QButtonGroup,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMenu,
    QPushButton,
    QRadioButton,
    QSizePolicy,
    QSpacerItem,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui.theme import DEXIA_AMBER, DEXIA_PORCELAIN, dexia_toolbar_logo_pixmap


class TopToolbar(QFrame):
    new_clicked = Signal()
    save_clicked = Signal()
    load_clicked = Signal()
    undo_clicked = Signal()
    redo_clicked = Signal()
    run_clicked = Signal()
    stop_clicked = Signal()
    estop_clicked = Signal()
    help_clicked = Signal()
    add_position_clicked = Signal()
    save_mode_changed = Signal(str)

    #: ``rad`` ou ``deg`` — angles dans l’UI
    unit_changed = Signal(str)
    #: code langue : ``en``, ``fr``, …
    language_changed = Signal(str)
    disconnect_requested = Signal()
    refresh_ports_requested = Signal()
    window_minimize_clicked = Signal()
    window_toggle_max_clicked = Signal()
    window_close_clicked = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("TopToolbar")
        self._unit_key = "rad"
        self._lang_code = "en"
        self._conn_connected = False
        self._conn_status_full = "Non connecté"
        self._build()

    @staticmethod
    def _vsep() -> QFrame:
        line = QFrame()
        line.setObjectName("ToolbarSep")
        line.setFixedWidth(1)
        line.setFixedHeight(26)
        return line

    @staticmethod
    def _polish(w: QWidget) -> None:
        s = w.style()
        if s is not None:
            s.unpolish(w)
            s.polish(w)

    def _circle_btn(self, text: str, obj_name: str, tooltip: str) -> QPushButton:
        b = QPushButton(text)
        b.setObjectName(obj_name)
        b.setToolTip(tooltip)
        b.setFixedSize(30, 30)
        b.setCursor(QCursor(Qt.CursorShape.PointingHandCursor))
        return b

    def _window_chrome_btn(self, text: str, obj_name: str, tooltip: str) -> QPushButton:
        b = QPushButton(text)
        b.setObjectName(obj_name)
        b.setToolTip(tooltip)
        b.setFixedSize(28, 28)
        b.setCursor(QCursor(Qt.CursorShape.PointingHandCursor))
        b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        return b

    def _toolbar_menu_btn(self, text: str, tooltip: str) -> QToolButton:
        b = QToolButton()
        b.setObjectName("ToolbarMenuBtn")
        b.setText(text)
        b.setToolTip(tooltip)
        b.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextOnly)
        b.setPopupMode(QToolButton.ToolButtonPopupMode.InstantPopup)
        b.setCursor(QCursor(Qt.CursorShape.PointingHandCursor))
        b.setAutoRaise(False)
        b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        return b

    def _build(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(8, 3, 10, 3)
        outer.setSpacing(0)

        row1 = QHBoxLayout()
        row1.setSpacing(6)

        brand_block = QWidget()
        brand_block.setObjectName("BrandBlock")
        bb = QHBoxLayout(brand_block)
        bb.setContentsMargins(0, 0, 4, 0)
        bb.setSpacing(10)

        brand = QLabel()
        brand.setObjectName("BrandLogo")
        brand.setScaledContents(False)
        brand.setAlignment(Qt.AlignmentFlag.AlignCenter)
        app = QApplication.instance()
        dpr = float(app.devicePixelRatio()) if app is not None else 1.0
        pix = dexia_toolbar_logo_pixmap(device_pixel_ratio=dpr)
        if pix is not None:
            brand.setPixmap(pix)
        else:
            brand.setText("DEXIA")
            brand.setStyleSheet(f"color: {DEXIA_PORCELAIN}; background: transparent; font-weight: 800;")
            pal_b = brand.palette()
            pal_b.setColor(QPalette.ColorRole.WindowText, QColor(DEXIA_PORCELAIN))
            brand.setPalette(pal_b)
        bb.addWidget(brand, 0, Qt.AlignmentFlag.AlignVCenter)
        self._brand_logo = brand

        wordmark = QLabel("DeXia")
        wordmark.setObjectName("BrandWordmark")
        tagline = QLabel("  ·  ROBOTICS")
        tagline.setObjectName("BrandTagline")
        _wm_style = f"color: {DEXIA_PORCELAIN}; background: transparent; font-weight: 800;"
        _tag_style = f"color: {DEXIA_AMBER}; background: transparent; font-weight: 600;"
        wordmark.setStyleSheet(_wm_style)
        tagline.setStyleSheet(_tag_style)
        pal_w = wordmark.palette()
        pal_w.setColor(QPalette.ColorRole.WindowText, QColor(DEXIA_PORCELAIN))
        wordmark.setPalette(pal_w)
        pal_t = tagline.palette()
        pal_t.setColor(QPalette.ColorRole.WindowText, QColor(DEXIA_AMBER))
        tagline.setPalette(pal_t)

        bb.addWidget(wordmark, 0, Qt.AlignmentFlag.AlignVCenter)
        bb.addWidget(tagline, 0, Qt.AlignmentFlag.AlignVCenter)

        row1.addWidget(brand_block)

        row1.addWidget(self._vsep())

        self._btn_file = self._toolbar_menu_btn("FILE", "Nouveau, enregistrer, ouvrir…")
        self._menu_file = QMenu(self._btn_file)
        self._menu_file.setObjectName("ToolbarDropdownMenu")
        for label, sig in (
            ("New", self.new_clicked),
            ("Save", self.save_clicked),
            ("Open…", self.load_clicked),
        ):
            act = QAction(label, self)
            act.triggered.connect(sig.emit)
            self._menu_file.addAction(act)
        self._menu_file.addSeparator()
        act_help = QAction("Help…", self)
        act_help.triggered.connect(self.help_clicked.emit)
        self._menu_file.addAction(act_help)
        self._btn_file.setMenu(self._menu_file)
        row1.addWidget(self._btn_file)

        row1.addWidget(self._vsep())

        self._btn_undo = self._circle_btn("↶", "StudioUndoBtn", "Undo (Ctrl+Z)")
        self._btn_redo = self._circle_btn("↷", "StudioRedoBtn", "Redo (Ctrl+Shift+Z)")
        self._btn_undo.clicked.connect(self.undo_clicked.emit)
        self._btn_redo.clicked.connect(self.redo_clicked.emit)
        row1.addWidget(self._btn_undo)
        row1.addWidget(self._btn_redo)

        self._btn_play = self._circle_btn("▶", "StudioPlayBtn", "Run program")
        self._btn_stop = self._circle_btn("■", "StudioStopBtn", "Stop execution")
        self._btn_play.clicked.connect(self.run_clicked.emit)
        self._btn_stop.clicked.connect(self.stop_clicked.emit)
        row1.addWidget(self._btn_play)
        row1.addWidget(self._btn_stop)

        self._btn_estop = QPushButton("E-STOP")
        self._btn_estop.setObjectName("EStopButton")
        self._btn_estop.setMinimumHeight(26)
        self._btn_estop.setMinimumWidth(72)
        self._btn_estop.setToolTip("Emergency stop")
        self._btn_estop.clicked.connect(self.estop_clicked.emit)
        row1.addWidget(self._btn_estop)

        row1.addWidget(self._vsep())

        mode_wrap = QFrame()
        mode_wrap.setObjectName("ToolModeBar")
        mode_wrap.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        ml = QHBoxLayout(mode_wrap)
        ml.setContentsMargins(6, 1, 6, 1)
        ml.setSpacing(4)
        self._rb_joints = QRadioButton("Joints")
        self._rb_pose = QRadioButton("Pose")
        self._rb_joints.setObjectName("StudioRadio")
        self._rb_pose.setObjectName("StudioRadio")
        self._rb_joints.setAutoFillBackground(False)
        self._rb_pose.setAutoFillBackground(False)
        self._rb_joints.setChecked(True)
        self._mode_grp = QButtonGroup(self)
        self._mode_grp.addButton(self._rb_joints)
        self._mode_grp.addButton(self._rb_pose)
        self._rb_joints.toggled.connect(self._emit_save_mode)
        self._rb_pose.toggled.connect(self._emit_save_mode)
        ml.addWidget(self._rb_joints)
        ml.addWidget(self._rb_pose)
        row1.addWidget(mode_wrap)

        row1.addWidget(self._vsep())

        self._btn_opts = self._toolbar_menu_btn("···", "Unités d’angle et langue")
        self._menu_opts = QMenu(self._btn_opts)
        self._menu_opts.setObjectName("ToolbarDropdownMenu")
        self._menu_opts.setToolTipsVisible(False)
        for key, label in (("rad", "Radians"), ("deg", "Degrés")):
            act = QAction(label, self)
            act.setData(("u", key))
            self._menu_opts.addAction(act)
        self._menu_opts.addSeparator()
        for code, label in (
            ("en", "English"),
            ("fr", "Français"),
            ("de", "Deutsch"),
            ("ru", "Русский"),
            ("zh", "中文"),
        ):
            act = QAction(label, self)
            act.setData(("l", code))
            self._menu_opts.addAction(act)
        self._menu_opts.triggered.connect(self._on_opts_menu_action)
        self._btn_opts.setMenu(self._menu_opts)

        row1.addWidget(self._vsep())

        self._btn_conn = self._toolbar_menu_btn("●  Non connecté", "Connexion robot / série")
        self._btn_conn.setObjectName("ConnStatusMenuBtn")
        self._btn_conn.setMaximumWidth(180)
        self._menu_conn = QMenu(self._btn_conn)
        self._menu_conn.setObjectName("ToolbarDropdownMenu")
        self._menu_conn.aboutToShow.connect(self._populate_conn_menu)
        self._btn_conn.setMenu(self._menu_conn)

        row1.addWidget(self._btn_conn)

        row1.addSpacerItem(QSpacerItem(4, 4, QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum))

        self._btn_add_pos = QPushButton("+ POSITION")
        self._btn_add_pos.setObjectName("StudioAddPositionBtn")
        self._btn_add_pos.setMinimumHeight(26)
        self._btn_add_pos.setMinimumWidth(120)
        self._btn_add_pos.setMaximumWidth(220)
        self._btn_add_pos.setToolTip(
            "Ajouter un bloc Déplacer (joints ou pose) depuis l’état courant ou une pose enregistrée."
        )
        self._btn_add_pos.clicked.connect(self.add_position_clicked.emit)
        row1.addWidget(self._btn_add_pos)

        row1.addSpacing(6)
        self._chrome_min = self._window_chrome_btn("\u2212", "WindowChromeMinBtn", "Réduire")
        self._chrome_max = self._window_chrome_btn("\u25A1", "WindowChromeMaxBtn", "Agrandir")
        self._chrome_close = self._window_chrome_btn("\u2715", "WindowChromeCloseBtn", "Fermer")
        self._chrome_min.clicked.connect(self.window_minimize_clicked.emit)
        self._chrome_max.clicked.connect(self.window_toggle_max_clicked.emit)
        self._chrome_close.clicked.connect(self.window_close_clicked.emit)
        row1.addWidget(self._chrome_min)
        row1.addWidget(self._chrome_max)
        row1.addWidget(self._chrome_close)

        outer.addLayout(row1)

        self.set_undo_enabled(False)
        self.set_redo_enabled(False)
        self._sync_options_tooltip()

    def _sync_options_tooltip(self) -> None:
        u = "RAD" if self._unit_key == "rad" else "DEG"
        self._btn_opts.setToolTip(
            f"Affichage angles : {u} · Langue : {self._lang_code.upper()} — cliquer pour modifier."
        )

    def _on_opts_menu_action(self, action: QAction) -> None:
        d = action.data()
        if not isinstance(d, tuple) or len(d) != 2:
            return
        kind, val = d
        if kind == "u" and val in ("rad", "deg"):
            self._unit_key = val
            self.unit_changed.emit(val)
            self._sync_options_tooltip()
        elif kind == "l" and isinstance(val, str):
            self._lang_code = val
            self.language_changed.emit(val)
            self._sync_options_tooltip()

    def _populate_conn_menu(self) -> None:
        self._menu_conn.clear()
        t = QAction(self._conn_status_full, self)
        t.setEnabled(False)
        self._menu_conn.addAction(t)
        self._menu_conn.addSeparator()
        if self._conn_connected:
            self._menu_conn.addAction("Déconnecter").triggered.connect(self.disconnect_requested.emit)
        self._menu_conn.addAction("Actualiser les ports").triggered.connect(self.refresh_ports_requested.emit)

    def _emit_save_mode(self) -> None:
        if self._rb_joints.isChecked():
            self.save_mode_changed.emit("joints")
        else:
            self.save_mode_changed.emit("pose")

    def save_mode(self) -> str:
        return "joints" if self._rb_joints.isChecked() else "pose"

    def angle_unit(self) -> str:
        return self._unit_key

    def language_code(self) -> str:
        return self._lang_code

    def brand_logo_label(self) -> QLabel:
        """Icône PNG DeXia dans la barre (cible de l’animation d’accueil)."""
        return self._brand_logo

    def sync_window_chrome_state(self, maximized_or_fullscreen: bool) -> None:
        """Met à jour l’icône du bouton agrandir / restaurer."""
        if maximized_or_fullscreen:
            self._chrome_max.setText("\u29C9")
            self._chrome_max.setToolTip("Restaurer")
        else:
            self._chrome_max.setText("\u25A1")
            self._chrome_max.setToolTip("Agrandir")

    @staticmethod
    def _should_start_window_drag(hit: QWidget | None) -> bool:
        """Ne pas démarrer un déplacement fenêtre depuis boutons / menus / radios."""
        w: QWidget | None = hit
        while w is not None:
            if isinstance(w, (QPushButton, QToolButton, QRadioButton, QMenu)):
                return False
            w = w.parentWidget()
        return True

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton and self._should_start_window_drag(
            self.childAt(event.position().toPoint())
        ):
            win = self.window()
            wh = win.windowHandle() if win is not None else None
            if wh is not None:
                wh.startSystemMove()
        super().mousePressEvent(event)

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton and self._should_start_window_drag(
            self.childAt(event.position().toPoint())
        ):
            self.window_toggle_max_clicked.emit()
            return
        super().mouseDoubleClickEvent(event)

    def set_undo_enabled(self, on: bool) -> None:
        self._btn_undo.setEnabled(on)

    def set_redo_enabled(self, on: bool) -> None:
        self._btn_redo.setEnabled(on)

    def set_connection_status(self, text: str, connected: bool) -> None:
        self._conn_status_full = text
        self._conn_connected = connected
        short = text if len(text) <= 32 else text[:29] + "…"
        self._btn_conn.setText(f"●  {short}")
        self._btn_conn.setToolTip(text)
        self._btn_conn.setProperty("state", "on" if connected else "off")
        self._polish(self._btn_conn)
