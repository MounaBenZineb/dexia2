"""Modern labeled navigation rail."""

from __future__ import annotations

from pathlib import Path

from PySide6.QtCore import QSize, Signal
from PySide6.QtGui import QIcon
from PySide6.QtWidgets import QButtonGroup, QFrame, QPushButton, QVBoxLayout, QWidget


def _project_icons_dir() -> Path:
    return Path(__file__).resolve().parent.parent.parent / "icons"


def _icon(name: str) -> QIcon:
    p = _project_icons_dir() / name
    return QIcon(str(p)) if p.is_file() else QIcon()


class LeftNavRail(QFrame):
    page_changed = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("LeftNavRail")
        self.setFixedWidth(180)
        self._buttons: list[QPushButton] = []
        self._build()

    def _build(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 14, 8, 14)
        lay.setSpacing(8)
        group = QButtonGroup(self)
        group.setExclusive(True)
        entries = [
            (0, "Pilotage", _icon("arm_command.svg")),
            (1, "Programme", _icon("stacked_blocks.svg")),
        ]
        for idx, text, icon in entries:
            btn = QPushButton(text)
            btn.setObjectName("NavIconButton")
            btn.setCheckable(True)
            btn.setIcon(icon)
            btn.setIconSize(QSize(20, 20))
            btn.clicked.connect(lambda _=False, i=idx: self._select(i))
            lay.addWidget(btn)
            group.addButton(btn)
            self._buttons.append(btn)
        if self._buttons:
            self._buttons[0].setChecked(True)
        lay.addStretch(1)

    def set_active_index(self, index: int) -> None:
        if 0 <= index < len(self._buttons):
            self._select(index)

    def _select(self, index: int) -> None:
        for i, b in enumerate(self._buttons):
            b.setChecked(i == index)
        self.page_changed.emit(index)
