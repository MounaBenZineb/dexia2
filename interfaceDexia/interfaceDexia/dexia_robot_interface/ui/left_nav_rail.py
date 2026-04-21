"""Barre de navigation verticale — icône 2 : deux blocs superposés (programmation par blocs)."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSize, Signal
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import (
    QFrame,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


def _project_icons_dir() -> Path:
    return Path(__file__).resolve().parent.parent.parent / "icons"


def _block_library_icon() -> QIcon:
    """Deux rectangles superposés (bibliothèque de blocs), style icône studio."""
    svg = _project_icons_dir() / "stacked_blocks.svg"
    if svg.is_file():
        return QIcon(str(svg))
    return QIcon()


def _arm_command_icon() -> QIcon:
    """Croix / commande bras — style Niryo (ARM COMMAND)."""
    svg = _project_icons_dir() / "arm_command.svg"
    if svg.is_file():
        return QIcon(str(svg))
    return QIcon()


class LeftNavRail(QFrame):
    """Rail étroit : bascule entre les vues principales."""

    page_changed = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("LeftNavRail")
        self.setFixedWidth(56)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(6, 12, 6, 12)
        layout.setSpacing(8)

        self._buttons: list[QPushButton] = []
        # 0 = Arm command (icône Niryo), 1 = Blocs, 2 = Accueil, …
        entries = [
            (0, None, "Arm command — joints & pose"),
            (1, None, "Programmation par blocs"),
            (2, "⌂", "Accueil"),
            (3, "◉", "Vision"),
            (4, "⚙", "Paramètres"),
            (5, "✎", "Outils"),
        ]
        blocks_icon = _block_library_icon()
        arm_icon = _arm_command_icon()
        icon_size = QSize(26, 26)

        for idx, text, tip in entries:
            b = QPushButton()
            b.setCheckable(True)
            b.setToolTip(tip)
            b.setMinimumSize(44, 44)
            b.setObjectName("NavIconButton")
            if idx == 0:
                if not arm_icon.isNull():
                    b.setIcon(arm_icon)
                    b.setIconSize(icon_size)
                else:
                    b.setText("✥")
            elif idx == 1:
                if not blocks_icon.isNull():
                    b.setIcon(blocks_icon)
                    b.setIconSize(icon_size)
                else:
                    b.setText("▤")
            else:
                b.setText(text or "")
            b.clicked.connect(lambda _=False, i=idx: self._select(i))
            layout.addWidget(b)
            self._buttons.append(b)

        self._buttons[0].setChecked(True)
        layout.addStretch(1)

    def set_active_index(self, index: int) -> None:
        if 0 <= index < len(self._buttons):
            self._select(index)

    def _select(self, index: int) -> None:
        for i, b in enumerate(self._buttons):
            b.setChecked(i == index)
        self.page_changed.emit(index)
