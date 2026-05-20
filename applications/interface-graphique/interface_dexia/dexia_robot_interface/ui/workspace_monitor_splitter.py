"""Splitter between workspaces with modern handle."""

from __future__ import annotations

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QFrame, QLabel, QSplitter, QSplitterHandle, QVBoxLayout


class WorkspaceMonitorSplitterHandle(QSplitterHandle):

    def __init__(self, orientation: Qt.Orientation, parent: QSplitter) -> None:
        super().__init__(orientation, parent)
        self.setObjectName("WorkspaceMonitorSplitterHandle")
        self.setMinimumWidth(14)
        self.setMaximumWidth(16)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        lay.addStretch(1)
        icon = QLabel("⋮⋮")
        icon.setObjectName("WorkspaceMonitorSplitterGrip")
        icon.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(icon)
        lay.addStretch(1)


class WorkspaceMonitorSplitter(QSplitter):

    def __init__(self, parent=None) -> None:
        super().__init__(Qt.Orientation.Horizontal, parent)
        self.setObjectName("WorkspaceMonitorSplitter")
        self.setHandleWidth(16)
        self.setChildrenCollapsible(False)

    def createHandle(self) -> QSplitterHandle:  # noqa: N802
        return WorkspaceMonitorSplitterHandle(self.orientation(), self)
