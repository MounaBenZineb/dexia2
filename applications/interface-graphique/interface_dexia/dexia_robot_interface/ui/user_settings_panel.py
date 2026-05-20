"""User profile and user management popup (MongoDB-backed)."""

from __future__ import annotations

from PySide6.QtCore import QEasingCurve, QPropertyAnimation, QSettings, Qt, Signal
from PySide6.QtGui import QColor
from PySide6.QtWidgets import (
    QComboBox,
    QDialog,
    QFrame,
    QFormLayout,
    QGraphicsDropShadowEffect,
    QGraphicsOpacityEffect,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPushButton,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QToolButton,
    QVBoxLayout,
    QWidget,
)
from dexia_robot_interface.routes import user_routes
from dexia_robot_interface.ui.theme import THEME_LIGHT, saved_theme_mode


_KEY_LAST_LOGIN_EMAIL = "auth/last_login_email"


def get_last_login_email() -> str:
    s = QSettings("Dexia", "DexiaRobotInterface")
    return str(s.value(_KEY_LAST_LOGIN_EMAIL, "")).strip()


def set_last_login_email(email: str) -> None:
    s = QSettings("Dexia", "DexiaRobotInterface")
    s.setValue(_KEY_LAST_LOGIN_EMAIL, email.strip().lower())


def _load_users() -> list[dict[str, str]]:
    return user_routes.list_users_for_table()


class AccountPanel(QFrame):
    credentials_saved = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._current_username = ""
        self._current_email = ""
        self.setObjectName("UserSettingsPanel")
        root = QVBoxLayout(self)
        root.setContentsMargins(22, 20, 22, 20)
        root.setSpacing(14)

        badge = QLabel("COMPTE")
        badge.setObjectName("UserBadge")
        root.addWidget(badge, alignment=Qt.AlignmentFlag.AlignLeft)

        title = QLabel("Compte utilisateur")
        title.setObjectName("UserSectionTitle")
        subtitle = QLabel("Mettez a jour votre email et votre mot de passe.")
        subtitle.setObjectName("UserSectionHint")
        subtitle.setWordWrap(True)
        root.addWidget(title)
        root.addWidget(subtitle)

        form = QFormLayout()
        form.setContentsMargins(0, 8, 0, 0)
        form.setSpacing(12)
        form.setLabelAlignment(Qt.AlignmentFlag.AlignLeft)

        self._email = QLineEdit()
        self._email.setPlaceholderText("Adresse email")
        self._email.setObjectName("UserField")
        self._password = QLineEdit()
        self._password.setEchoMode(QLineEdit.EchoMode.Password)
        self._password.setPlaceholderText("Laisser vide pour conserver le mot de passe actuel")
        self._password.setObjectName("UserField")
        self._btn_show_password = QToolButton()
        self._btn_show_password.setObjectName("PasswordRevealBtn")
        self._btn_show_password.setText("Afficher")
        self._btn_show_password.setCheckable(True)
        self._btn_show_password.clicked.connect(self._toggle_password_visibility)

        email_label = QLabel("✉  Email")
        email_label.setObjectName("UserFieldLabel")
        pwd_label = QLabel("🔒  Mot de passe")
        pwd_label.setObjectName("UserFieldLabel")
        pwd_row = QWidget()
        pwd_row_l = QHBoxLayout(pwd_row)
        pwd_row_l.setContentsMargins(0, 0, 0, 0)
        pwd_row_l.setSpacing(8)
        pwd_row_l.addWidget(self._password, 1)
        pwd_row_l.addWidget(self._btn_show_password, 0)
        form.addRow(email_label, self._email)
        form.addRow(pwd_label, pwd_row)
        root.addLayout(form)

        self._msg = QLabel("")
        self._msg.setObjectName("UserMessage")
        root.addWidget(self._msg)

        self._btn_save = QPushButton("✓ Enregistrer les modifications")
        self._btn_save.setObjectName("UserSaveBtn")
        self._btn_save.setCursor(Qt.CursorShape.PointingHandCursor)
        self._btn_save.clicked.connect(self._on_save)
        root.addWidget(self._btn_save, alignment=Qt.AlignmentFlag.AlignLeft)
        root.addStretch(1)
        self.reload()

    def set_active_user(self, profile: dict[str, str] | None) -> None:
        p = profile or {}
        self._current_username = str(p.get("username", "")).strip()
        self._current_email = str(p.get("email", "")).strip().lower()
        self.reload()

    def reload(self) -> None:
        if not self._current_username or not self._current_email:
            self._email.clear()
            self._password.clear()
            self._password.setPlaceholderText("Laisser vide pour conserver le mot de passe actuel")
            return
        doc = user_routes.get_user_for_edit(self._current_username, self._current_email)
        if doc:
            self._email.setText(str(doc.get("email", "")).strip())
            self._current_email = str(doc.get("email", "")).strip().lower()
        else:
            self._email.setText(self._current_email)
        self._password.clear()
        self._password.setPlaceholderText("Laisser vide pour conserver le mot de passe actuel")

    def _on_save(self) -> None:
        email = self._email.text().strip()
        pwd = self._password.text().strip()
        if "@" not in email or "." not in email:
            self._msg.setText("Email invalide.")
            return
        if pwd and len(pwd) < 4:
            self._msg.setText("Mot de passe trop court (min 4 caractères).")
            return
        ok, err = user_routes.update_user_credentials(
            username=self._current_username,
            old_email=self._current_email,
            new_email=email,
            new_password=pwd if pwd else None,
        )
        if not ok:
            self._msg.setText(err or "Impossible de mettre à jour ce compte.")
            return
        self._current_email = email.strip().lower()
        self._msg.setText("Identifiants enregistrés.")
        self.credentials_saved.emit(email)

    def _toggle_password_visibility(self, checked: bool) -> None:
        self._password.setEchoMode(QLineEdit.EchoMode.Normal if checked else QLineEdit.EchoMode.Password)
        self._btn_show_password.setText("Masquer" if checked else "Afficher")


class AddUserPanel(QFrame):
    user_added = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("UserSettingsPanel")
        root = QVBoxLayout(self)
        root.setContentsMargins(22, 20, 22, 20)
        root.setSpacing(14)

        badge = QLabel("AJOUTER UTILISATEUR")
        badge.setObjectName("UserBadge")
        root.addWidget(badge, alignment=Qt.AlignmentFlag.AlignLeft)

        title = QLabel("Ajouter un nouvel utilisateur")
        title.setObjectName("UserSectionTitle")
        subtitle = QLabel("Creation d'un compte avec badge RFID pour le controle d'acces.")
        subtitle.setObjectName("UserSectionHint")
        subtitle.setWordWrap(True)
        root.addWidget(title)
        root.addWidget(subtitle)

        form = QFormLayout()
        form.setContentsMargins(0, 8, 0, 0)
        form.setSpacing(12)

        self._username = QLineEdit()
        self._username.setObjectName("UserField")
        self._username.setPlaceholderText("Nom utilisateur")
        self._rfid = QLineEdit()
        self._rfid.setObjectName("UserField")
        self._rfid.setPlaceholderText("Numéro carte RFID")
        self._email = QLineEdit()
        self._email.setObjectName("UserField")
        self._email.setPlaceholderText("Email")
        self._role = QComboBox()
        self._role.setObjectName("UserField")
        self._role.addItems(["Admin", "Utilisateur"])
        self._password = QLineEdit()
        self._password.setObjectName("UserField")
        self._password.setPlaceholderText("Mot de passe")
        self._password.setEchoMode(QLineEdit.EchoMode.Password)

        for text, field in (
            ("👤  Nom utilisateur", self._username),
            ("🛡  Rôle", self._role),
            ("🪪  Carte RFID", self._rfid),
            ("✉  Email", self._email),
            ("🔒  Mot de passe", self._password),
        ):
            lbl = QLabel(text)
            lbl.setObjectName("UserFieldLabel")
            form.addRow(lbl, field)
        root.addLayout(form)

        self._msg = QLabel("")
        self._msg.setObjectName("UserMessage")
        root.addWidget(self._msg)

        self._btn_add = QPushButton("＋ Ajouter utilisateur")
        self._btn_add.setObjectName("UserSaveBtn")
        self._btn_add.clicked.connect(self._on_add)
        root.addWidget(self._btn_add, alignment=Qt.AlignmentFlag.AlignLeft)
        root.addStretch(1)

    def _on_add(self) -> None:
        username = self._username.text().strip()
        rfid = self._rfid.text().strip()
        email = self._email.text().strip()
        role = self._role.currentText().strip() or "Utilisateur"
        password = self._password.text().strip()
        if not username or not rfid or not email or not password:
            self._msg.setText("Tous les champs sont obligatoires.")
            return
        if "@" not in email or "." not in email:
            self._msg.setText("Email invalide.")
            return
        users = _load_users()
        if any(u["username"].lower() == username.lower() for u in users):
            self._msg.setText("Nom utilisateur déjà existant.")
            return
        ok, err = user_routes.create_user(
            username=username,
            role=role,
            rfid=rfid,
            email=email,
            password=password,
        )
        if not ok:
            self._msg.setText(err or "Impossible d'ajouter l'utilisateur.")
            return
        self._msg.setText("Utilisateur ajouté avec succès.")
        self._username.clear()
        self._rfid.clear()
        self._email.clear()
        self._password.clear()
        self._role.setCurrentIndex(1)
        self.user_added.emit()


class UsersPanel(QFrame):
    users_changed = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("UserSettingsPanel")
        root = QVBoxLayout(self)
        root.setContentsMargins(22, 20, 22, 20)
        root.setSpacing(14)

        badge = QLabel("UTILISATEURS")
        badge.setObjectName("UserBadge")
        root.addWidget(badge, alignment=Qt.AlignmentFlag.AlignLeft)
        title = QLabel("Gestion des utilisateurs")
        title.setObjectName("UserSectionTitle")
        subtitle = QLabel("Consultez, modifiez et securisez les cartes RFID des users.")
        subtitle.setObjectName("UserSectionHint")
        root.addWidget(title)
        root.addWidget(subtitle)

        self._table = QTableWidget(0, 5)
        self._table.setObjectName("UsersTable")
        self._table.setHorizontalHeaderLabels(["Nom", "Rôle", "Carte RFID", "Email", "Mot de passe (haché)"])
        hdr = self._table.horizontalHeader()
        hdr.setStretchLastSection(False)
        hdr.setMinimumSectionSize(72)
        hdr.setDefaultAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        _mins = (200, 150, 280, 340)
        for col, mw in enumerate(_mins):
            hdr.setSectionResizeMode(col, QHeaderView.ResizeMode.Interactive)
            self._table.setColumnWidth(col, mw)
        hdr.setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        self._table.setColumnWidth(4, 140)
        self._table.verticalHeader().setVisible(False)
        self._table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self._table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self._table.setMouseTracking(True)
        self._table.viewport().setMouseTracking(True)
        self._table.itemSelectionChanged.connect(self._sync_selection)
        root.addWidget(self._table, 1)

        edit_row = QHBoxLayout()
        edit_row.setSpacing(8)
        self._edit_rfid = QLineEdit()
        self._edit_rfid.setObjectName("UserField")
        self._edit_rfid.setPlaceholderText("Nouveau numéro RFID")
        self._btn_update = QPushButton("🪪 Mettre a jour RFID")
        self._btn_update.setObjectName("UserSaveBtn")
        self._btn_update.clicked.connect(self._update_rfid)
        self._btn_delete = QPushButton("🗑 Supprimer user")
        self._btn_delete.clicked.connect(self._delete_user)
        edit_row.addWidget(self._edit_rfid, 1)
        edit_row.addWidget(self._btn_update)
        edit_row.addWidget(self._btn_delete)
        root.addLayout(edit_row)

        self._msg = QLabel("")
        self._msg.setObjectName("UserMessage")
        root.addWidget(self._msg)

        self.reload()

    def reload(self) -> None:
        users = _load_users()
        self._table.setRowCount(len(users))
        for i, u in enumerate(users):
            self._table.setItem(i, 0, QTableWidgetItem(u["username"]))
            self._table.setItem(i, 1, QTableWidgetItem(u.get("role", "Utilisateur")))
            self._table.setItem(i, 2, QTableWidgetItem(u["rfid"]))
            self._table.setItem(i, 3, QTableWidgetItem(u["email"]))
            self._table.setItem(i, 4, QTableWidgetItem("••••••••"))
        _floor = (200, 150, 280, 340)
        for col in range(4):
            self._table.resizeColumnToContents(col)
            self._table.setColumnWidth(col, max(self._table.columnWidth(col), _floor[col]))
        self._sync_selection()

    def _selected_index(self) -> int:
        rows = self._table.selectionModel().selectedRows()
        return int(rows[0].row()) if rows else -1

    def _selected_user_from_table(self) -> dict[str, str] | None:
        idx = self._selected_index()
        if idx < 0:
            return None
        cols: list[str] = []
        for c in range(4):
            it = self._table.item(idx, c)
            if it is None:
                return None
            cols.append(it.text())
        return {"username": cols[0], "role": cols[1], "rfid": cols[2], "email": cols[3]}

    def _sync_selection(self) -> None:
        idx = self._selected_index()
        users = _load_users()
        enabled = 0 <= idx < len(users)
        self._btn_update.setEnabled(enabled)
        self._btn_delete.setEnabled(enabled)
        self._edit_rfid.setEnabled(enabled)
        self._edit_rfid.setText(users[idx]["rfid"] if enabled else "")

    def _update_rfid(self) -> None:
        u = self._selected_user_from_table()
        if u is None:
            self._msg.setText("Sélectionnez un utilisateur.")
            return
        new_rfid = self._edit_rfid.text().strip()
        if not new_rfid:
            self._msg.setText("RFID invalide.")
            return
        ok, err = user_routes.update_rfid(username=u["username"], email=u["email"], new_rfid=new_rfid)
        if not ok:
            self._msg.setText(err or "Mise à jour RFID impossible.")
            return
        self.reload()
        self._msg.setText("Carte RFID mise à jour.")
        self.users_changed.emit()

    def _delete_user(self) -> None:
        u = self._selected_user_from_table()
        if u is None:
            return
        dlg: QWidget | None = self.parent()
        while dlg is not None and not isinstance(dlg, UserSettingsDialog):
            dlg = dlg.parent()
        if dlg is not None:
            cp = getattr(dlg, "_current_user_profile", None) or {}
            if str(cp.get("email", "")).strip().lower() == u["email"].strip().lower():
                self._msg.setText("Vous ne pouvez pas supprimer votre propre compte depuis cette liste.")
                return
        ok, err = user_routes.delete_user(username=u["username"], email=u["email"])
        if not ok:
            self._msg.setText(err or "Suppression impossible.")
            return
        username = u["username"]
        self.reload()
        self._msg.setText(f"Utilisateur supprimé : {username}")
        self.users_changed.emit()


class UserSettingsDialog(QDialog):
    credentials_saved = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Compte utilisateur")
        self.setModal(True)
        self.resize(1040, 700)
        self.setMinimumSize(940, 620)
        self.setObjectName("UserSettingsDialog")
        self.setWindowFlags(self.windowFlags() & ~Qt.WindowType.WindowContextHelpButtonHint)

        root = QVBoxLayout(self)
        root.setContentsMargins(18, 18, 18, 16)
        root.setSpacing(12)

        hero = QFrame()
        hero.setObjectName("UserHero")
        hero_l = QVBoxLayout(hero)
        hero_l.setContentsMargins(16, 12, 16, 12)
        hero_l.setSpacing(2)
        hero_title = QLabel("Dexia Security Center")
        hero_title.setObjectName("UserHeroTitle")
        hero_sub = QLabel("Gérez les comptes et les accès RFID dans une interface sécurisée.")
        hero_sub.setObjectName("UserHeroSub")
        hero_sub.setWordWrap(True)
        hero_l.addWidget(hero_title)
        hero_l.addWidget(hero_sub)
        root.addWidget(hero, 0)

        content = QHBoxLayout()
        content.setSpacing(12)

        nav = QFrame()
        nav.setObjectName("UserNav")
        nav_l = QVBoxLayout(nav)
        nav_l.setContentsMargins(12, 12, 12, 12)
        nav_l.setSpacing(8)

        self._stack = QStackedWidget()
        self._stack.setObjectName("UserStack")
        self._account = AccountPanel(self)
        self._users = UsersPanel(self)
        self._add_user = AddUserPanel(self)
        self._account.credentials_saved.connect(self.credentials_saved.emit)
        self._add_user.user_added.connect(self._on_users_updated)
        self._users.users_changed.connect(self._on_users_updated)
        self._stack.addWidget(self._account)
        self._stack.addWidget(self._users)
        self._stack.addWidget(self._add_user)

        self._nav_buttons: list[QPushButton] = []
        for idx, label in enumerate(("👤  Compte", "👥  Utilisateurs", "➕  Ajouter utilisateur")):
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setObjectName("UserNavBtn")
            btn.clicked.connect(lambda checked=False, i=idx: self._set_section(i))
            nav_l.addWidget(btn)
            self._nav_buttons.append(btn)
        nav_l.addStretch(1)
        content.addWidget(nav, 0)
        content.addWidget(self._stack, 1)
        root.addLayout(content, 1)

        actions = QHBoxLayout()
        actions.addStretch(1)
        close_btn = QPushButton("Fermer")
        close_btn.setObjectName("UserCloseBtn")
        close_btn.setCursor(Qt.CursorShape.PointingHandCursor)
        close_btn.clicked.connect(self.accept)
        actions.addWidget(close_btn)
        root.addLayout(actions)

        self._theme_mode = saved_theme_mode()
        self._access_role = "Admin"
        self._current_user_profile: dict[str, str] = {
            "source": "user",
            "role": "",
            "username": "",
            "email": "",
        }
        self._apply_depth_effects(self._theme_mode, hero, nav, self._account, self._users, self._add_user)
        self._apply_theme_styles(self._theme_mode)
        self._set_section(0)

    def _set_section(self, index: int) -> None:
        if self._access_role != "Admin" and index in (1, 2):
            index = 0
        target = self._stack.widget(index)
        effect = target.graphicsEffect()
        if not isinstance(effect, QGraphicsOpacityEffect):
            effect = QGraphicsOpacityEffect(target)
            target.setGraphicsEffect(effect)
        effect.setOpacity(0.0)
        self._stack.setCurrentIndex(index)
        anim = QPropertyAnimation(effect, b"opacity", self)
        anim.setDuration(190)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        anim.finished.connect(lambda: target.setGraphicsEffect(None))
        self._section_anim = anim
        anim.start()
        for i, b in enumerate(self._nav_buttons):
            b.setChecked(i == index)

    def _on_users_updated(self) -> None:
        if self._access_role != "Admin":
            return
        self._users.reload()
        self._set_section(1)

    @staticmethod
    def _apply_depth_effects(theme_mode: str, *widgets: QWidget) -> None:
        shadow = QColor(2, 6, 20, 120) if theme_mode != THEME_LIGHT else QColor(34, 50, 89, 60)
        for w in widgets:
            fx = QGraphicsDropShadowEffect(w)
            fx.setBlurRadius(32)
            fx.setOffset(0, 12)
            fx.setColor(shadow)
            w.setGraphicsEffect(fx)

    def open_with_latest_values(self) -> int:
        self._theme_mode = saved_theme_mode()
        self._apply_theme_styles(self._theme_mode)
        self._account.set_active_user(self._current_user_profile)
        self._account.reload()
        if self._access_role == "Admin":
            self._users.reload()
        self._set_section(0)
        return self.exec()

    def set_access_role(self, role: str) -> None:
        self._access_role = "Admin" if str(role).strip().lower() == "admin" else "Utilisateur"
        is_admin = self._access_role == "Admin"
        if len(self._nav_buttons) >= 3:
            self._nav_buttons[1].setVisible(is_admin)
            self._nav_buttons[2].setVisible(is_admin)
        if not is_admin:
            self._set_section(0)

    def set_current_user(self, profile: dict[str, str] | None) -> None:
        p = profile or {}
        source = str(p.get("source", "user")).strip().lower()
        role = str(p.get("role", "Utilisateur")).strip() or "Utilisateur"
        username = str(p.get("username", "")).strip()
        email = str(p.get("email", "")).strip()
        self._current_user_profile = {
            "source": "admin" if source == "admin" else "user",
            "role": role,
            "username": username,
            "email": email,
        }
        self._account.set_active_user(self._current_user_profile)

    def _apply_theme_styles(self, mode: str) -> None:
        if mode == THEME_LIGHT:
            self.setStyleSheet(
                """
                #UserSettingsDialog {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                        stop:0 #f6f9ff, stop:0.45 #edf3ff, stop:1 #e5ecff);
                    border: 1px solid #bed0ff;
                    border-radius: 20px;
                }
                #UserHero {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #ffffff, stop:1 #f1f6ff);
                    border: 1px solid #cfdbff;
                    border-radius: 14px;
                }
                #UserHeroTitle {
                    color: #14264f;
                    font-size: 18px;
                    font-weight: 900;
                    letter-spacing: 0.02em;
                    background: transparent;
                }
                #UserHeroSub {
                    color: #4d618e;
                    font-size: 13px;
                    font-weight: 600;
                    background: transparent;
                }
                #UserNav {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                        stop:0 #f8fbff, stop:1 #eef4ff);
                    border: 1px solid #d0ddff;
                    border-radius: 16px;
                    min-width: 188px;
                }
                #UserNavBtn {
                    min-height: 46px;
                    text-align: left;
                    padding: 0 14px;
                    border-radius: 12px;
                    border: 1px solid #d4dfff;
                    color: #1f2f54;
                    background: #ffffff;
                    font-size: 16px;
                    font-weight: 800;
                }
                #UserNavBtn:hover {
                    border: 1px solid #f3c300;
                    color: #172a52;
                    background: #fff8de;
                }
                #UserNavBtn:checked {
                    border: 1px solid #f3c300;
                    color: #131a31;
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #ffd11f, stop:1 #ffe372);
                }
                #UserStack {
                    background: rgba(255,255,255,0.52);
                    border: 1px solid #cfddff;
                    border-radius: 18px;
                    padding: 8px;
                }
                #UserSettingsPanel {
                    background: #ffffff;
                    border: 1px solid #d3e0ff;
                    border-radius: 18px;
                }
                #UserBadge {
                    color: #101726;
                    background: #ffd300;
                    border-radius: 11px;
                    padding: 4px 12px;
                    font-size: 13px;
                    font-weight: 900;
                    letter-spacing: 0.08em;
                }
                #UserSectionTitle {
                    color: #14264f;
                    font-size: 38px;
                    font-weight: 900;
                    background: transparent;
                    letter-spacing: 0.01em;
                }
                #UserSectionHint {
                    color: #42557f;
                    font-size: 16px;
                    font-weight: 600;
                    background: transparent;
                }
                #UserFieldLabel {
                    color: #27395f;
                    font-size: 16px;
                    font-weight: 800;
                    background: transparent;
                    padding-right: 10px;
                }
                #UserField {
                    min-height: 52px;
                    border: 1px solid #c9d8ff;
                    border-radius: 14px;
                    background: #f6f9ff;
                    color: #1a2845;
                    padding: 0 15px;
                    font-size: 16px;
                    selection-background-color: #ffe48a;
                }
                #UserField:focus {
                    border: 1px solid #f3c300;
                    background: #ffffff;
                }
                QComboBox#UserField {
                    padding-right: 34px;
                }
                QComboBox#UserField::drop-down {
                    subcontrol-origin: padding;
                    subcontrol-position: top right;
                    width: 30px;
                    border-left: 1px solid #c9d8ff;
                    background: #ecf3ff;
                    border-top-right-radius: 14px;
                    border-bottom-right-radius: 14px;
                }
                QComboBox#UserField::down-arrow {
                    image: none;
                    width: 0px;
                    height: 0px;
                }
                QComboBox#UserField QAbstractItemView {
                    border: 1px solid #cad9ff;
                    background: #ffffff;
                    color: #1c2d4f;
                    selection-background-color: #ffe48a;
                    selection-color: #1c2d4f;
                    outline: 0;
                    padding: 4px;
                }
                #PasswordRevealBtn {
                    min-height: 52px;
                    min-width: 108px;
                    border-radius: 12px;
                    border: 1px solid #c9d8ff;
                    background: #f1f6ff;
                    color: #22345a;
                    font-size: 14px;
                    font-weight: 700;
                }
                #PasswordRevealBtn:hover {
                    border: 1px solid #f3c300;
                    color: #16284c;
                    background: #fff9e6;
                }
                #PasswordRevealBtn:checked {
                    border: 1px solid #f3c300;
                    background: #fff0bd;
                    color: #14264d;
                }
                #UserSaveBtn {
                    min-height: 52px;
                    padding: 0 24px;
                    border-radius: 15px;
                    border: 1px solid #f3c300;
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #ffd11f, stop:1 #ffe16a);
                    color: #121826;
                    font-size: 17px;
                    font-weight: 900;
                    letter-spacing: 0.02em;
                }
                #UserSaveBtn:hover {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #ffd941, stop:1 #ffeb87);
                }
                #UserSaveBtn:pressed {
                    background: #f1c738;
                }
                #UserMessage {
                    color: #235fa8;
                    font-weight: 700;
                    min-height: 18px;
                    background: transparent;
                }
                #UsersTable {
                    border: 1px solid #d0deff;
                    border-radius: 13px;
                    background: #fafdff;
                    gridline-color: #e6edff;
                    color: #223354;
                    selection-background-color: #ffe594;
                }
                #UsersTable::item { padding: 6px; }
                #UsersTable::item:hover {
                    background: #fff4c8;
                    color: #17274a;
                    border: 1px solid #f3c300;
                }
                #UsersTable QHeaderView::section {
                    background: #ebf2ff;
                    color: #223658;
                    border: none;
                    padding: 8px;
                    font-weight: 800;
                }
                QPushButton {
                    min-height: 38px;
                    padding: 0 14px;
                    border-radius: 11px;
                    border: 1px solid #d1ddff;
                    background: #f4f8ff;
                    color: #25355a;
                    font-weight: 700;
                }
                QPushButton:hover {
                    border: 1px solid #f3c300;
                    color: #1b2a49;
                    background: #fff9ea;
                }
                #UserCloseBtn {
                    min-height: 42px;
                    min-width: 124px;
                    border-radius: 12px;
                    border: 1px solid #c7d8ff;
                    background: #f3f8ff;
                    color: #223257;
                    font-weight: 800;
                }
                #UserCloseBtn:hover {
                    border: 1px solid #f3c300;
                    color: #162446;
                    background: #fff6dd;
                }
                """
            )
        else:
            self.setStyleSheet(
                """
                #UserSettingsDialog {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                        stop:0 rgba(16,23,49,250), stop:0.55 rgba(10,17,37,250), stop:1 rgba(6,11,26,250));
                    border: 1px solid rgba(170, 194, 255, 0.28);
                    border-radius: 20px;
                }
                #UserHero {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 rgba(20, 34, 74, 0.92), stop:1 rgba(13, 24, 53, 0.92));
                    border: 1px solid rgba(118, 160, 255, 0.26);
                    border-radius: 14px;
                }
                #UserHeroTitle {
                    color: #ffd94d;
                    font-size: 18px;
                    font-weight: 900;
                    letter-spacing: 0.02em;
                    background: transparent;
                }
                #UserHeroSub {
                    color: rgba(215, 226, 255, 0.90);
                    font-size: 13px;
                    font-weight: 600;
                    background: transparent;
                }
                #UserNav {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                        stop:0 rgba(17, 28, 61, 0.90), stop:1 rgba(11, 20, 45, 0.92));
                    border: 1px solid rgba(118, 160, 255, 0.24);
                    border-radius: 16px;
                    min-width: 188px;
                }
                #UserNavBtn {
                    min-height: 46px;
                    text-align: left;
                    padding: 0 14px;
                    border-radius: 12px;
                    border: 1px solid rgba(153, 179, 255, 0.30);
                    color: #e8eeff;
                    background: rgba(33, 44, 79, 0.72);
                    font-size: 16px;
                    font-weight: 800;
                }
                #UserNavBtn:hover {
                    border: 1px solid rgba(255, 212, 0, 0.66);
                    color: #ffe66f;
                    background: rgba(47, 61, 104, 0.84);
                }
                #UserNavBtn:checked {
                    border: 1px solid #ffd400;
                    color: #121524;
                    background: #ffd400;
                }
                #UserStack {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
                        stop:0 rgba(14, 23, 52, 0.62), stop:1 rgba(9, 16, 37, 0.62));
                    border: 1px solid rgba(118, 160, 255, 0.22);
                    border-radius: 18px;
                    padding: 8px;
                }
                #UserSettingsPanel {
                    background: rgba(8, 15, 38, 0.78);
                    border: 1px solid rgba(118, 160, 255, 0.24);
                    border-radius: 18px;
                }
                #UserBadge {
                    color: #10121b;
                    background: #f8d400;
                    border-radius: 11px;
                    padding: 4px 12px;
                    font-size: 13px;
                    font-weight: 900;
                    letter-spacing: 0.08em;
                }
                #UserSectionTitle {
                    color: #ffd400;
                    font-size: 34px;
                    font-weight: 900;
                    background: transparent;
                    letter-spacing: 0.02em;
                }
                #UserSectionHint {
                    color: rgba(226, 233, 255, 0.92);
                    font-size: 15px;
                    background: transparent;
                }
                #UserFieldLabel {
                    color: #e8ecff;
                    font-size: 15px;
                    font-weight: 800;
                    background: transparent;
                }
                #UserField {
                    min-height: 50px;
                    border: 1px solid rgba(153, 179, 255, 0.30);
                    border-radius: 14px;
                    background: qlineargradient(x1:0,y1:0,x2:1,y2:1,
                        stop:0 rgba(36, 48, 84, 0.94), stop:1 rgba(28, 38, 70, 0.96));
                    color: #f4f7ff;
                    padding: 0 15px;
                    font-size: 16px;
                    selection-background-color: rgba(255, 212, 0, 0.40);
                }
                #UserField:focus {
                    border: 1px solid #ffd400;
                    background: rgba(46, 60, 102, 0.98);
                }
                QComboBox#UserField {
                    padding-right: 34px;
                }
                QComboBox#UserField::drop-down {
                    subcontrol-origin: padding;
                    subcontrol-position: top right;
                    width: 30px;
                    border-left: 1px solid rgba(153, 179, 255, 0.30);
                    background: rgba(31, 43, 77, 0.95);
                    border-top-right-radius: 14px;
                    border-bottom-right-radius: 14px;
                }
                QComboBox#UserField::down-arrow {
                    image: none;
                    width: 0px;
                    height: 0px;
                }
                QComboBox#UserField QAbstractItemView {
                    border: 1px solid rgba(153, 179, 255, 0.30);
                    background: rgba(18, 26, 50, 0.98);
                    color: #eaf0ff;
                    selection-background-color: rgba(255, 212, 0, 0.34);
                    selection-color: #fff3b7;
                    outline: 0;
                    padding: 4px;
                }
                #PasswordRevealBtn {
                    min-height: 50px;
                    min-width: 100px;
                    border-radius: 12px;
                    border: 1px solid rgba(153, 179, 255, 0.30);
                    background: rgba(29, 40, 74, 0.94);
                    color: #e9efff;
                    font-weight: 700;
                }
                #PasswordRevealBtn:hover {
                    border: 1px solid rgba(255, 212, 0, 0.74);
                    color: #ffd400;
                }
                #PasswordRevealBtn:checked {
                    border: 1px solid #ffd400;
                    background: rgba(54, 45, 12, 0.84);
                    color: #ffe46a;
                }
                #UserSaveBtn {
                    min-height: 52px;
                    padding: 0 22px;
                    border-radius: 15px;
                    border: 1px solid #ffd400;
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #f8cd00, stop:1 #ffd81d);
                    color: #121524;
                    font-size: 16px;
                    font-weight: 900;
                    letter-spacing: 0.03em;
                }
                #UserSaveBtn:hover {
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 #ffe04a, stop:1 #ffea72);
                }
                #UserSaveBtn:pressed {
                    background: #d8b607;
                }
                #UserMessage {
                    color: #9dd6ff;
                    font-weight: 700;
                    min-height: 18px;
                    background: transparent;
                }
                #UsersTable {
                    border: 1px solid rgba(118, 160, 255, 0.26);
                    border-radius: 13px;
                    background: rgba(25, 34, 63, 0.84);
                    gridline-color: rgba(118, 160, 255, 0.16);
                    color: #eef3ff;
                    selection-background-color: rgba(255, 212, 0, 0.28);
                }
                #UsersTable::item { padding: 6px; }
                #UsersTable::item:hover {
                    background: rgba(255, 212, 0, 0.22);
                    color: #fff6cc;
                    border: 1px solid rgba(255, 212, 0, 0.62);
                }
                #UsersTable QHeaderView::section {
                    background: rgba(38, 49, 86, 0.94);
                    color: #d7e2ff;
                    border: none;
                    padding: 8px;
                    font-weight: 800;
                }
                QPushButton {
                    min-height: 38px;
                    padding: 0 14px;
                    border-radius: 11px;
                    border: 1px solid rgba(153, 179, 255, 0.30);
                    background: rgba(26, 35, 65, 0.92);
                    color: #edf2ff;
                    font-weight: 700;
                }
                QPushButton:hover {
                    border: 1px solid rgba(255, 212, 0, 0.74);
                    color: #ffe46a;
                }
                #UserCloseBtn {
                    min-height: 42px;
                    min-width: 124px;
                    border-radius: 12px;
                    border: 1px solid rgba(153, 179, 255, 0.42);
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 rgba(34, 47, 84, 0.96), stop:1 rgba(42, 57, 99, 0.96));
                    color: #f2f6ff;
                    font-weight: 800;
                }
                #UserCloseBtn:hover {
                    border: 1px solid rgba(255, 212, 0, 0.78);
                    color: #fff3b2;
                    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                        stop:0 rgba(47, 62, 108, 0.98), stop:1 rgba(61, 76, 129, 0.98));
                }
                """
            )
