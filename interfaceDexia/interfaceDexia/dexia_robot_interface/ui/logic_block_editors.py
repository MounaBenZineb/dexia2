"""Blocs Logic C-shape (if / try) — couleur #5C81A6, emboîtement comme Niryo Studio."""

from __future__ import annotations

from typing import Any

from PySide6.QtCore import QTimer, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui import block_programming as bp


def _logic_if_double_hole_path(
    w: float,
    h: float,
    hole1: QRectF,
    hole2: QRectF,
) -> QPainterPath:
    """Contour puzzle vertical avec deux trous (if + else)."""
    outer = bp._puzzle_block_path(w, h)
    if outer.isEmpty():
        return outer
    p = outer
    for rect in (hole1, hole2):
        inner = QPainterPath()
        inner.addRoundedRect(rect, 3.0, 3.0)
        p = p.subtracted(inner)
    return p


def _logic_try_hole_path(
    w: float,
    h: float,
    head_h: float,
    footer_h: float,
    rail_w: float,
) -> QPainterPath:
    """Un trou entre en-tête Try et bandeau « On failure »."""
    outer = bp._puzzle_block_path(w, h)
    if w < 48:
        return outer
    inner_left = rail_w + bp._LOOP_INNER_PAD
    inner_top = head_h + 2.0
    inner_w = max(8.0, w - inner_left - 8.0)
    inner_h = max(8.0, h - inner_top - footer_h - bp._TAB_H - 2.0)
    inner = QPainterPath()
    inner.addRoundedRect(QRectF(inner_left, inner_top, inner_w, inner_h), 3.0, 3.0)
    return outer.subtracted(inner)


class LogicIfBlockEditor(QFrame):
    """If / else avec deux emplacements (deux « bouches » C)."""

    data_changed = Signal()

    _HEAD = 40.0
    _ELSE_BAR = 28.0
    _RAIL = 14.0
    _FOOT = 16.0

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("LogicIfBlockEditor")
        self.setAutoFillBackground(False)
        self.setMinimumWidth(300)

        self._cond = QLineEdit()
        self._cond.setObjectName("BlockLineEdit")
        self._cond.setText(str(self._data.get("condition", "true")))
        self._cond.textChanged.connect(self._emit_changed)

        head = QHBoxLayout()
        head.setSpacing(6)
        gear = QLabel("⚙")
        gear.setObjectName("BlockTitle")
        if_lbl = QLabel("if")
        if_lbl.setObjectName("BlockTitle")
        do_lbl = QLabel("do")
        do_lbl.setObjectName("BlockInnerLabel")
        head.addWidget(gear)
        head.addWidget(if_lbl)
        head.addWidget(self._cond, 1)
        head.addWidget(do_lbl)

        self._nested_if = bp.ProgramFlowList(nested=True)
        self._nested_if.program_changed.connect(self._on_nested)

        self._else_lbl = QLabel("else")
        self._else_lbl.setObjectName("BlockTitle")

        self._nested_else = bp.ProgramFlowList(nested=True)
        self._nested_else.program_changed.connect(self._on_nested)

        self._nest1_wrap = QWidget()
        self._nest1_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        n1 = QVBoxLayout(self._nest1_wrap)
        n1.setContentsMargins(int(self._RAIL + 4), 0, 0, 0)
        n1.addWidget(self._nested_if)

        self._nest2_wrap = QWidget()
        self._nest2_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        n2 = QVBoxLayout(self._nest2_wrap)
        n2.setContentsMargins(int(self._RAIL + 4), 0, 0, 0)
        n2.addWidget(self._nested_else)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(
            12,
            int(8 + bp._NOTCH_D),
            12,
            int(8 + bp._TAB_H),
        )
        layout.setSpacing(4)
        layout.addLayout(head)
        layout.addWidget(self._nest1_wrap, 1)
        layout.addWidget(self._else_lbl)
        layout.addWidget(self._nest2_wrap, 1)

        self._load_nested()
        QTimer.singleShot(0, self._resize_in_parent)

    def _emit_changed(self, *_a: Any) -> None:
        self.data_changed.emit()
        self._resize_in_parent()

    def _on_nested(self) -> None:
        self.data_changed.emit()
        self.updateGeometry()
        self._resize_in_parent()

    def _resize_in_parent(self) -> None:
        self.updateGeometry()
        w = self.parentWidget()
        while w is not None and not isinstance(w, bp.ProgramFlowList):
            w = w.parentWidget()
        if isinstance(w, bp.ProgramFlowList):
            w.refresh_item_height_for_editor(self)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        if w < 20 or h < 20:
            return
        g1 = self._nest1_wrap.geometry()
        g2 = self._nest2_wrap.geometry()
        hole1 = QRectF(g1.adjusted(2, 2, -2, -2))
        hole2 = QRectF(g2.adjusted(2, 2, -2, -2))
        path = _logic_if_double_hole_path(w, h, hole1, hole2)
        if path.isEmpty():
            path = bp._puzzle_block_path(w, h)
        fill = bp._niryo_fill_color(self._data)
        p.fillPath(path, fill)
        edge = QColor(fill).darker(120)
        p.setPen(QPen(edge, 1.15))
        p.drawPath(path)

    def _load_nested(self) -> None:
        for lst, key in (
            (self._nested_if, "steps"),
            (self._nested_else, "else_steps"),
        ):
            lst.blockSignals(True)
            try:
                lst.clear()
                steps = self._data.get(key)
                if not isinstance(steps, list):
                    steps = []
                for step in steps:
                    if isinstance(step, dict):
                        lst.append_block_data(dict(step), emit=False)
            finally:
                lst.blockSignals(False)

    def data(self) -> dict[str, Any]:
        def collect(flow: bp.ProgramFlowList) -> list[dict[str, Any]]:
            out: list[dict[str, Any]] = []
            for i in range(flow.count()):
                w = flow.itemWidget(flow.item(i))
                if w is not None and hasattr(w, "data") and callable(w.data):
                    out.append(w.data())
            return out

        self._data["type"] = "logic_if"
        self._data["condition"] = self._cond.text()
        self._data["steps"] = collect(self._nested_if)
        self._data["else_steps"] = collect(self._nested_else)
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        self._cond.setText(str(self._data.get("condition", "true")))
        self._load_nested()

    def sizeHint(self) -> Any:
        from PySide6.QtCore import QSize

        h1 = sum(
            self._nested_if.itemWidget(self._nested_if.item(i)).sizeHint().height()
            + self._nested_if.spacing()
            for i in range(self._nested_if.count())
            if self._nested_if.itemWidget(self._nested_if.item(i))
        )
        h2 = sum(
            self._nested_else.itemWidget(self._nested_else.item(i)).sizeHint().height()
            + self._nested_else.spacing()
            for i in range(self._nested_else.count())
            if self._nested_else.itemWidget(self._nested_else.item(i))
        )
        h1 = max(h1, bp._LOOP_SLOT_MIN)
        h2 = max(h2, bp._LOOP_SLOT_MIN)
        h = (
            int(bp._NOTCH_D + 8 + self._HEAD + 4)
            + int(h1)
            + int(self._ELSE_BAR)
            + int(h2)
            + int(self._FOOT + bp._TAB_H + 12)
        )
        return QSize(max(300, self.minimumWidth()), h)


class LogicTryBlockEditor(QFrame):
    """Try N times + slot + On failure CONTINUE|STOP."""

    data_changed = Signal()

    _HEAD = 38.0
    _FOOT = 44.0

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("LogicTryBlockEditor")
        self.setAutoFillBackground(False)
        self.setMinimumWidth(300)

        self._attempts = QSpinBox()
        self._attempts.setObjectName("BlockSpin")
        self._attempts.setRange(1, 999)
        self._attempts.setValue(int(self._data.get("attempts", 10)))
        self._attempts.valueChanged.connect(self._emit_changed)

        head = QHBoxLayout()
        head.setSpacing(6)
        t1 = QLabel("Try")
        t1.setObjectName("BlockTitle")
        t2 = QLabel("times")
        t2.setObjectName("BlockInnerLabel")
        head.addWidget(t1)
        head.addWidget(self._attempts)
        head.addWidget(t2)
        head.addStretch(1)

        self._nested = bp.ProgramFlowList(nested=True)
        self._nested.program_changed.connect(self._on_nested)

        foot = QHBoxLayout()
        foot.setSpacing(8)
        fl = QLabel("On failure, do:")
        fl.setObjectName("BlockInnerLabel")
        self._on_fail = QComboBox()
        self._on_fail.setObjectName("BlockCombo")
        self._on_fail.addItems(["CONTINUE", "STOP"])
        v = str(self._data.get("on_failure", "continue")).upper()
        self._on_fail.setCurrentText(v if v in ("CONTINUE", "STOP") else "CONTINUE")
        self._on_fail.currentTextChanged.connect(self._emit_changed)
        foot.addWidget(fl)
        foot.addWidget(self._on_fail, 1)

        self._nest_wrap = QWidget()
        self._nest_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        nl = QVBoxLayout(self._nest_wrap)
        nl.setContentsMargins(int(bp._LOOP_RAIL_W + 4), 0, 0, 0)
        nl.addWidget(self._nested)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(
            12,
            int(8 + bp._NOTCH_D),
            12,
            int(8 + bp._TAB_H),
        )
        layout.setSpacing(4)
        layout.addLayout(head)
        layout.addWidget(self._nest_wrap, 1)
        layout.addLayout(foot)

        self._load_nested()
        QTimer.singleShot(0, self._resize_in_parent)

    def _emit_changed(self, *_a: Any) -> None:
        self.data_changed.emit()
        self._resize_in_parent()

    def _on_nested(self) -> None:
        self.data_changed.emit()
        self.updateGeometry()
        self._resize_in_parent()

    def _resize_in_parent(self) -> None:
        self.updateGeometry()
        w = self.parentWidget()
        while w is not None and not isinstance(w, bp.ProgramFlowList):
            w = w.parentWidget()
        if isinstance(w, bp.ProgramFlowList):
            w.refresh_item_height_for_editor(self)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        if w < 8 or h < 8:
            return
        path = _logic_try_hole_path(w, h, self._HEAD, self._FOOT, bp._LOOP_RAIL_W)
        if path.isEmpty():
            path = bp._puzzle_block_path(w, h)
        fill = bp._niryo_fill_color(self._data)
        p.fillPath(path, fill)
        edge = QColor(fill).darker(120)
        p.setPen(QPen(edge, 1.15))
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
        of = self._on_fail.currentText().lower()
        self._data["type"] = "logic_try"
        self._data["attempts"] = int(self._attempts.value())
        self._data["on_failure"] = of
        self._data["steps"] = steps
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        self._attempts.setValue(int(self._data.get("attempts", 10)))
        v = str(self._data.get("on_failure", "continue")).upper()
        self._on_fail.setCurrentText(v if v in ("CONTINUE", "STOP") else "CONTINUE")
        self._load_nested()

    def sizeHint(self) -> Any:
        from PySide6.QtCore import QSize

        nested_h = int(bp._LOOP_SLOT_MIN)
        for i in range(self._nested.count()):
            w = self._nested.itemWidget(self._nested.item(i))
            if w is not None:
                nested_h += w.sizeHint().height() + self._nested.spacing()
        h = (
            int(bp._NOTCH_D + 8 + self._HEAD + 4)
            + nested_h
            + int(self._FOOT + bp._TAB_H + 12)
        )
        return QSize(max(300, self.minimumWidth()), h)
