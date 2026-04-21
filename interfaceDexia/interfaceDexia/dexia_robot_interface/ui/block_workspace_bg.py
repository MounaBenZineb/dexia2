"""Fond workspace + grille de points (style Blockly / studio)."""

from __future__ import annotations

from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import QFrame


class DotGridWorkspace(QFrame):
    """Zone script façon Niryo Studio : gris clair + grille de points discrète."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("DotGridWorkspace")

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        # Fond type capture Niryo / Blockly (gris clair uniforme, pas blanc pur)
        p.fillRect(self.rect(), QColor(236, 239, 241))
        pen = QPen(QColor(176, 184, 192))
        pen.setWidth(1)
        p.setPen(pen)
        step = 20
        for x in range(0, self.width() + 1, step):
            for y in range(0, self.height() + 1, step):
                p.drawPoint(x, y)
