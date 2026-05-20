"""Boucles C-block : while / for / for each — même rendu que repeat (manuel Niryo)."""

from __future__ import annotations

from typing import Any

from PySide6.QtCore import QTimer, Qt, QSize, Signal
from PySide6.QtGui import QColor, QPainter, QPen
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


class LoopVariantEditor(QFrame):
    """repeat while | count with | for each — zone interne pour blocs imbriqués."""

    data_changed = Signal()

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("LoopVariantEditor")
        self.setAutoFillBackground(False)
        self.setMinimumWidth(300)
        self._kind = str(self._data.get("type", ""))

        head = QHBoxLayout()
        head.setSpacing(6)
        self._widgets: dict[str, Any] = {}

        if self._kind == "loop_while":
            r = QLabel("repeat")
            r.setObjectName("BlockTitle")
            self._mode = QComboBox()
            self._mode.setObjectName("BlockCombo")
            self._mode.addItems(["while", "until"])
            self._mode.setCurrentText(str(self._data.get("mode", "while")))
            self._mode.currentTextChanged.connect(self._emit_changed)
            self._cond = QLineEdit()
            self._cond.setObjectName("BlockLineEdit")
            self._cond.setText(str(self._data.get("condition", "true")))
            self._cond.textChanged.connect(self._emit_changed)
            do = QLabel("do")
            do.setObjectName("BlockInnerLabel")
            head.addWidget(r)
            head.addWidget(self._mode)
            head.addWidget(self._cond, 1)
            head.addWidget(do)
            self._widgets["mode"] = self._mode
            self._widgets["cond"] = self._cond
        elif self._kind == "loop_for":
            c = QLabel("count with")
            c.setObjectName("BlockTitle")
            self._vname = QLineEdit()
            self._vname.setObjectName("BlockLineEdit")
            self._vname.setText(str(self._data.get("var", "i")))
            self._vname.textChanged.connect(self._emit_changed)
            self._vfrom = QSpinBox()
            self._vfrom.setObjectName("BlockSpin")
            self._vfrom.setRange(-100000, 100000)
            self._vfrom.setValue(int(self._data.get("from", 0)))
            self._vfrom.valueChanged.connect(self._emit_changed)
            self._vto = QSpinBox()
            self._vto.setObjectName("BlockSpin")
            self._vto.setRange(-100000, 100000)
            self._vto.setValue(int(self._data.get("to", 10)))
            self._vto.valueChanged.connect(self._emit_changed)
            self._vby = QSpinBox()
            self._vby.setObjectName("BlockSpin")
            self._vby.setRange(1, 1000)
            self._vby.setValue(int(self._data.get("by", 1)))
            self._vby.valueChanged.connect(self._emit_changed)
            head.addWidget(c)
            head.addWidget(self._vname)
            head.addWidget(QLabel("from"))
            head.addWidget(self._vfrom)
            head.addWidget(QLabel("to"))
            head.addWidget(self._vto)
            head.addWidget(QLabel("by"))
            head.addWidget(self._vby)
            do = QLabel("do")
            do.setObjectName("BlockInnerLabel")
            head.addWidget(do)
        elif self._kind == "loop_for_each":
            f = QLabel("for each")
            f.setObjectName("BlockTitle")
            self._vname = QLineEdit()
            self._vname.setObjectName("BlockLineEdit")
            self._vname.setText(str(self._data.get("var", "item")))
            self._vname.textChanged.connect(self._emit_changed)
            self._lst = QLineEdit()
            self._lst.setObjectName("BlockLineEdit")
            self._lst.setText(str(self._data.get("list_expr", "")))
            self._lst.textChanged.connect(self._emit_changed)
            head.addWidget(f)
            head.addWidget(self._vname)
            head.addWidget(QLabel("in list"))
            head.addWidget(self._lst, 1)

        head.addStretch(1)

        self._nested = bp.ProgramFlowList(nested=True)
        self._nested.program_changed.connect(self._on_nested)

        nest_wrap = QWidget()
        nest_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        nest_l = QVBoxLayout(nest_wrap)
        nest_l.setContentsMargins(int(bp._LOOP_RAIL_W + 4), 0, 0, 0)
        nest_l.addWidget(self._nested)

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
        self._data["steps"] = steps
        if self._kind == "loop_while":
            self._data["mode"] = self._mode.currentText()
            self._data["condition"] = self._cond.text()
        elif self._kind == "loop_for":
            self._data["var"] = self._vname.text()
            self._data["from"] = int(self._vfrom.value())
            self._data["to"] = int(self._vto.value())
            self._data["by"] = int(self._vby.value())
        elif self._kind == "loop_for_each":
            self._data["var"] = self._vname.text()
            self._data["list_expr"] = self._lst.text()
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        if self._kind == "loop_while":
            self._mode.setCurrentText(str(self._data.get("mode", "while")))
            self._cond.setText(str(self._data.get("condition", "true")))
        elif self._kind == "loop_for":
            self._vname.setText(str(self._data.get("var", "i")))
            self._vfrom.setValue(int(self._data.get("from", 0)))
            self._vto.setValue(int(self._data.get("to", 10)))
            self._vby.setValue(int(self._data.get("by", 1)))
        elif self._kind == "loop_for_each":
            self._vname.setText(str(self._data.get("var", "item")))
            self._lst.setText(str(self._data.get("list_expr", "")))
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
