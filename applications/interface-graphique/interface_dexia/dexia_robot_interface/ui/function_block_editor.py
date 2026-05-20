"""Blocs fonctions C-shape : to function … / avec return — manuel Niryo."""

from __future__ import annotations

from typing import Any

from PySide6.QtCore import QTimer, Qt, QSize, Signal
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui import block_programming as bp


class FunctionCreateEditor(QFrame):
    """to function [name] + pile interne ; variante avec return."""

    data_changed = Signal()

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("FunctionCreateEditor")
        self.setAutoFillBackground(False)
        self.setMinimumWidth(300)
        self._with_return = str(self._data.get("type")) == "func_create_return"

        head = QHBoxLayout()
        to_l = QLabel("to")
        to_l.setObjectName("BlockTitle")
        self._name = QLineEdit()
        self._name.setObjectName("BlockLineEdit")
        self._name.setText(str(self._data.get("name", "my_func")))
        self._name.textChanged.connect(self._emit_changed)
        head.addWidget(to_l)
        head.addWidget(self._name, 1)
        if self._with_return:
            ret = QLabel("return")
            ret.setObjectName("BlockInnerLabel")
            head.addWidget(ret)
        head.addStretch(1)

        self._nested = bp.ProgramFlowList(nested=True)
        self._nested.program_changed.connect(self._on_nested)

        nest_wrap = QWidget()
        nest_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        nl = QVBoxLayout(nest_wrap)
        nl.setContentsMargins(int(bp._LOOP_RAIL_W + 4), 0, 0, 0)
        nl.addWidget(self._nested)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(
            12,
            int(8 + bp._NOTCH_D),
            12,
            int(8 + bp._TAB_H),
        )
        layout.setSpacing(6)
        layout.addLayout(head)
        layout.addWidget(nest_wrap, 1)

        self._load_nested()
        QTimer.singleShot(0, self._resize)

    def _emit_changed(self, *_a: Any) -> None:
        self.data_changed.emit()
        self._resize()

    def _on_nested(self) -> None:
        self.data_changed.emit()
        self.updateGeometry()
        self._bubble_resize()

    def _bubble_resize(self) -> None:
        w = self.parentWidget()
        while w is not None and not isinstance(w, bp.ProgramFlowList):
            w = w.parentWidget()
        if isinstance(w, bp.ProgramFlowList):
            w.refresh_item_height_for_editor(self)

    def _resize(self) -> None:
        self.updateGeometry()
        self._bubble_resize()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        if w < 8 or h < 8:
            return
        path = bp._c_loop_block_path(
            w,
            h,
            bp._LOOP_HEAD_H,
            bp._LOOP_FOOT_H,
            bp._LOOP_RAIL_W,
        )
        if path.isEmpty():
            path = bp._puzzle_block_path(w, h)
        fill = bp._niryo_fill_color(self._data)
        p.fillPath(path, fill)
        p.setPen(QPen(QColor(fill).darker(120), 1.15))
        p.drawPath(path)

    def _load_nested(self) -> None:
        self._nested.blockSignals(True)
        try:
            self._nested.clear()
            steps = self._data.get("steps")
            if not isinstance(steps, list):
                steps = []
            for step in steps:
                if isinstance(step, dict):
                    self._nested.append_block_data(dict(step), emit=False)
        finally:
            self._nested.blockSignals(False)

    def data(self) -> dict[str, Any]:
        steps: list[dict[str, Any]] = []
        for i in range(self._nested.count()):
            w = self._nested.itemWidget(self._nested.item(i))
            if w is not None and hasattr(w, "data") and callable(w.data):
                steps.append(w.data())
        self._data["steps"] = steps
        self._data["name"] = self._name.text()
        self._data["type"] = "func_create_return" if self._with_return else "func_create"
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        self._name.setText(str(self._data.get("name", "my_func")))
        self._load_nested()

    def sizeHint(self) -> QSize:
        nested_h = int(bp._LOOP_SLOT_MIN)
        for i in range(self._nested.count()):
            w = self._nested.itemWidget(self._nested.item(i))
            if w is not None:
                nested_h += w.sizeHint().height() + self._nested.spacing()
        h = (
            int(bp._NOTCH_D + 8 + bp._LOOP_HEAD_H + 6)
            + nested_h
            + int(bp._LOOP_FOOT_H + bp._TAB_H + 10)
        )
        return QSize(max(300, self.minimumWidth()), h)
