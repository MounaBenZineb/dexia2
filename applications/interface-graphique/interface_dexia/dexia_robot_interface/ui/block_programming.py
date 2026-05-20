"""Programmation par blocs — style studio DeXia (catégories, pastilles, workspace, doc par catégorie)."""

from __future__ import annotations

from typing import Any

from PySide6.QtCore import (
    QByteArray,
    QEvent,
    QMimeData,
    QObject,
    QPoint,
    QPointF,
    QRectF,
    QSize,
    Qt,
    QAbstractAnimation,
    QPropertyAnimation,
    QVariantAnimation,
    QEasingCurve,
    QTimer,
    Signal,
)
from PySide6.QtGui import (
    QBrush,
    QColor,
    QDrag,
    QDragEnterEvent,
    QDragMoveEvent,
    QDropEvent,
    QFont,
    QIcon,
    QKeyEvent,
    QKeySequence,
    QShortcut,
    QPainter,
    QPainterPath,
    QPen,
    QPixmap,
)
from PySide6.QtWidgets import (
    QAbstractSpinBox,
    QAbstractItemView,
    QApplication,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QListView,
    QMenu,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QTextBrowser,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.ui import studio_block_kinds as sbk
from dexia_robot_interface.ui.block_category_docs import category_documentation_html
from dexia_robot_interface.ui.block_workspace_bg import DotGridWorkspace
from dexia_robot_interface.ui.theme import THEME_LIGHT, dexia_logo_pixmap, saved_theme_mode

MIME_BLOCK = "application/x-dexia-block-type"

# Géométrie type Blockly / Niryo : encoche + languette (légèrement compactée)
_BLOCK_SHAPE_SCALE = 0.90
_NOTCH_W = 40.0 * _BLOCK_SHAPE_SCALE
_NOTCH_D = 6.0 * _BLOCK_SHAPE_SCALE
_TAB_W = 44.0 * _BLOCK_SHAPE_SCALE
_TAB_H = 8.0 * _BLOCK_SHAPE_SCALE
_CORNER_R = 4.0

# Bloc « repeat » (C-block)
_LOOP_HEAD_H = 42.0
_LOOP_FOOT_H = 18.0
_LOOP_RAIL_W = 14.0
_LOOP_SLOT_MIN = 36.0
_LOOP_INNER_PAD = 6.0


def _puzzle_block_path(w: float, h: float) -> QPainterPath:
    """Contour empilable : coins arrondis, encoche en haut (emboîtement), languette en bas."""
    if w < 24 or h < 20:
        return QPainterPath()
    tw, th = _TAB_W, _TAB_H
    nw, nd = _NOTCH_W, _NOTCH_D
    r = _CORNER_R
    outer = QPainterPath()
    outer.addRoundedRect(QRectF(0, 0, w, h - th), r, r)
    notch = QPainterPath()
    notch.addRect(QRectF((w - nw) / 2, -0.5, nw, nd + 1.0))
    path = outer.subtracted(notch)
    tab = QPainterPath()
    tab.addRoundedRect(QRectF((w - tw) / 2, h - th, tw, th), 3, 3)
    return path.united(tab)


def _c_loop_block_path(
    w: float,
    h: float,
    head_h: float,
    foot_h: float,
    rail_w: float,
) -> QPainterPath:
    """Bloc C « repeat » : même encoche/languette + trou intérieur pour la pile (workspace visible)."""
    if w < 48 or h < 48:
        return _puzzle_block_path(w, h)
    outer = _puzzle_block_path(w, h)
    inner_left = rail_w + _LOOP_INNER_PAD
    inner_top = head_h + 2.0
    inner_w = max(8.0, w - inner_left - 8.0)
    inner_h = max(8.0, h - inner_top - foot_h - _TAB_H - 2.0)
    inner = QPainterPath()
    inner.addRoundedRect(QRectF(inner_left, inner_top, inner_w, inner_h), 3.0, 3.0)
    return outer.subtracted(inner)


def _horizontal_value_block_path(w: float, h: float) -> QPainterPath:
    """Bloc valeur / expression : languette gauche + encoche droite (comme Blockly)."""
    if w < 28 or h < 18:
        return QPainterPath()
    tw = 10.0
    nw = 10.0
    nd = min(h * 0.55, 16.0)
    r = 4.0
    body = QPainterPath()
    body.addRoundedRect(QRectF(tw, 0, w - tw - 1, h), r, r)
    tab = QPainterPath()
    th = min(h * 0.5, 14.0)
    tab.addRoundedRect(QRectF(0, (h - th) / 2, tw, th), 2.0, 2.0)
    path = body.united(tab)
    notch = QPainterPath()
    notch.addRect(QRectF(w - nw - 0.5, (h - nd) / 2, nw + 1.5, nd + 1.0))
    return path.subtracted(notch)


def _logic_block_layout(data: dict[str, Any]) -> str:
    """vertical | horizontal | compact (null)."""
    t = str(data.get("type", ""))
    if t == "logic_null":
        return "compact"
    if t in (
        "logic_compare_math",
        "logic_compare_bool",
        "logic_not",
        "logic_bool_const",
    ):
        return "horizontal"
    if t in ("logic_ternary",):
        return "vertical"
    return "vertical"


def is_logic_horizontal_block(data: dict[str, Any]) -> bool:
    return _logic_block_layout(data) == "horizontal"


def is_logic_compact_block(data: dict[str, Any]) -> bool:
    return _logic_block_layout(data) == "compact"


def is_studio_horizontal_block(data: dict[str, Any]) -> bool:
    return sbk.is_horizontal_type(str(data.get("type", "")))


# Catégories — couleurs alignées manuel / capture Niryo Studio (barre latérale)
CATEGORIES: list[tuple[str, str, str]] = [
    ("logic", "Logic", "#5C81A6"),
    ("loops", "Loops", "#4CAF50"),
    ("math", "Math", "#5C6BC0"),
    ("lists", "Lists", "#9966FF"),
    ("variables", "Variables", "#E91E8C"),
    ("functions", "Functions", "#7E57C2"),
    ("utility", "Utility", "#C2B280"),
    ("arm", "Arm", "#2E7D32"),
    ("movement", "Movement", "#4A90E2"),
    ("io", "I/O", "#D32F2F"),
    ("io_ned2", "Extended I/O", "#E57373"),
    ("tool", "Tool", "#FF8F00"),
    ("frames", "Frames", "#5C81A6"),
    ("vision", "Vision", "#00897B"),
    ("conveyor", "Conveyor", "#78909C"),
    ("light_sound", "Light - Sound", "#EC407A"),
]

BLOCK_LABELS: dict[str, str] = {
    **sbk.BLOCK_LABELS,
    "move_joints": "Move joints",
    "move_pose": "Move pose",
    "gripper_open": "Release with Gripper or Vacuum",
    "gripper_close": "Grasp with Gripper or Vacuum",
    "wait": "Wait for",
    "comment": "Comment",
    "conveyor_control": "Control conveyor",
    "logic_if": "if / else",
    "logic_compare_math": "compare = ≠ < …",
    "logic_compare_bool": "and / or",
    "logic_not": "not",
    "logic_bool_const": "true / false",
    "logic_null": "null",
    "logic_ternary": "test if / else",
    "logic_try": "Try / Except",
}

_BLOCKS_CAT: dict[str, list[str]] = {
    k: list(v) for k, v in sbk.BLOCKS_BY_CATEGORY.items()
}
_BLOCKS_CAT["logic"] = [
    "logic_if",
    "logic_compare_math",
    "logic_compare_bool",
    "logic_not",
    "logic_bool_const",
    "logic_null",
    "logic_ternary",
    "logic_try",
]
_BLOCKS_CAT["arm"] = ["move_joints", "move_pose", *sbk.BLOCKS_BY_CATEGORY["arm"]]
_BLOCKS_CAT["tool"] = ["gripper_open", "gripper_close", *sbk.BLOCKS_BY_CATEGORY["tool"]]

BLOCKS_BY_CATEGORY: dict[str, list[str]] = _BLOCKS_CAT


def _category_color_icon(hex_color: str) -> QIcon:
    """Barre verticale colorée (style Niryo — languette à gauche du libellé)."""
    w, h = 6, 22
    pm = QPixmap(w, h)
    pm.fill(QColor(0, 0, 0, 0))
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.setBrush(QColor(hex_color))
    p.setPen(QPen(QColor(0, 0, 0, 40)))
    p.drawRoundedRect(0, 1, w - 1, h - 2, 2, 2)
    p.end()
    return QIcon(pm)


def palette_block_icon(kind: str) -> QIcon:
    """Mini aperçu DEXIA BLOCKS (même couleur que le bloc dans le workspace)."""
    data = default_block_dict(kind)
    fill = _niryo_fill_color(data)
    w, h = 228, 46
    pm = QPixmap(w, h)
    pm.fill(QColor(0, 0, 0, 0))
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    t = str(data.get("type", ""))
    if (
        t.startswith("logic_") and _logic_block_layout(data) != "vertical"
    ) or sbk.is_horizontal_type(t):
        path = _horizontal_value_block_path(float(w - 8), float(h - 8))
    else:
        path = _puzzle_block_path(float(w - 8), float(h - 6))
    p.translate(5, 5)
    p.fillPath(path, fill)
    p.setPen(QPen(fill.darker(125), 1.15))
    p.drawPath(path)
    # Reflet léger pour un rendu plus moderne.
    p.setPen(QPen(QColor(255, 255, 255, 80), 1.0))
    p.drawLine(14, 4, w - 22, 4)
    p.setPen(QColor("#ffffff"))
    f = QFont()
    f.setPointSize(9)
    f.setBold(True)
    p.setFont(f)
    label = BLOCK_LABELS.get(kind, kind)
    if len(label) > 30:
        label = label[:28] + "…"
    p.drawText(
        QRectF(18, 0, w - 40, h - 10),
        int(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft),
        label,
    )
    p.end()
    return QIcon(pm)


def default_block_dict(kind: str) -> dict[str, Any]:
    p = sbk.default_payload(kind)
    if p is not None:
        return p
    if kind == "move_joints":
        return {"type": "move", "joints": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
    if kind == "move_pose":
        return {"type": "pose", "pose": [0.15, 0.0, 0.2, 0.0, 0.0, 0.0]}
    if kind == "gripper_open":
        return {"type": "gripper", "state": "open"}
    if kind == "gripper_close":
        return {"type": "gripper", "state": "close"}
    if kind == "wait":
        return {"type": "wait", "duration": 1.0}
    if kind == "loop":
        return {
            "type": "loop",
            "count": 2,
            "steps": [{"type": "wait", "duration": 0.2}],
        }
    if kind == "comment":
        return {"type": "comment", "text": "Comment"}
    if kind == "conveyor_control":
        return {
            "type": "conveyor",
            "conveyor_id": 1,
            "speed_percent": 100,
            "direction": "forward",
        }
    if kind == "logic_if":
        return {
            "type": "logic_if",
            "condition": "true",
            "steps": [],
            "else_steps": [],
        }
    if kind == "logic_compare_math":
        return {
            "type": "logic_compare_math",
            "left": 0.0,
            "op": "=",
            "right": 0.0,
        }
    if kind == "logic_compare_bool":
        return {"type": "logic_compare_bool", "left": 1.0, "op": "and", "right": 1.0}
    if kind == "logic_not":
        return {"type": "logic_not", "value": 1.0}
    if kind == "logic_bool_const":
        return {"type": "logic_bool_const", "value": "true"}
    if kind == "logic_null":
        return {"type": "logic_null"}
    if kind == "logic_ternary":
        return {
            "type": "logic_ternary",
            "test": "1",
            "if_true": "1",
            "if_false": "0",
        }
    if kind == "logic_try":
        return {
            "type": "logic_try",
            "attempts": 10,
            "on_failure": "continue",
            "steps": [],
        }
    return {"type": "wait", "duration": 0.1}


def block_title(data: dict[str, Any]) -> str:
    t = str(data.get("type", ""))
    if t in ("move", "move_joints"):
        return "Move joints"
    if t in ("pose", "move_pose"):
        return "Move pose"
    if t == "gripper":
        st = str(data.get("state", "open"))
        return (
            "Release with Gripper or Vacuum"
            if st == "open"
            else "Grasp with Gripper or Vacuum"
        )
    if t == "wait":
        return "Wait for"
    if t == "loop":
        return f"Repeat {int(data.get('count', 1))} times"
    if t == "comment":
        return "Comment"
    if t == "conveyor":
        return "Control conveyor"
    if t == "logic_if":
        return "if / else"
    if t == "logic_compare_math":
        return "compare"
    if t == "logic_compare_bool":
        return "and / or"
    if t == "logic_not":
        return "not"
    if t == "logic_bool_const":
        return "true / false"
    if t == "logic_null":
        return "null"
    if t == "logic_ternary":
        return "test"
    if t == "logic_try":
        return "Try"
    if t in sbk.TYPE_TO_LABEL:
        return sbk.TYPE_TO_LABEL[t]
    return t


def _block_style_class(data: dict[str, Any]) -> str:
    return sbk.style_class_for_type(str(data.get("type", "")))


def _niryo_fill_color(data: dict[str, Any]) -> QColor:
    """Couleurs manuel DeXia / studio (STUDIO_FILL)."""
    cls = _block_style_class(data)
    hx = sbk.STUDIO_FILL.get(cls, sbk.STUDIO_FILL["default"])
    return QColor(hx)


class BlockEditorWidget(QFrame):
    """Bloc empilable façon studio : encoche haut + languette bas + fond catégorie."""

    data_changed = Signal()

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("BlockEditor")
        self.setAutoFillBackground(False)
        self._build()
        self._apply_block_class()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        if w < 4 or h < 4:
            return
        if (
            is_logic_horizontal_block(self._data)
            or is_logic_compact_block(self._data)
            or is_studio_horizontal_block(self._data)
        ):
            path = _horizontal_value_block_path(w, h)
        else:
            path = _puzzle_block_path(w, h)
        fill = _niryo_fill_color(self._data)
        p.fillPath(path, fill)
        edge = QColor(fill)
        edge = edge.darker(120)
        p.setPen(QPen(edge, 1.15))
        p.drawPath(path)

    def _apply_block_class(self) -> None:
        cls = _block_style_class(self._data)
        self.setProperty("blockClass", cls)
        self.style().unpolish(self)
        self.style().polish(self)
        self.update()

    def data(self) -> dict[str, Any]:
        self._sync_from_ui()
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        self._apply_block_class()
        self._load_ui()

    def _build(self) -> None:
        layout = QVBoxLayout(self)
        _m = 0.80
        layout.setContentsMargins(
            int(14 * _m),
            int((10 + _NOTCH_D) * _m),
            int(14 * _m),
            int((10 + _TAB_H) * _m),
        )
        layout.setSpacing(4)
        head = QHBoxLayout()
        self._title = QLabel(block_title(self._data))
        self._title.setObjectName("BlockTitle")
        head.addWidget(self._title)
        head.addStretch(1)
        layout.addLayout(head)

        self._grid = QGridLayout()
        self._grid.setHorizontalSpacing(7)
        self._grid.setVerticalSpacing(4)
        layout.addLayout(self._grid)
        self._widgets: dict[str, Any] = {}
        self._load_ui()

    def _style_spin(self, spin: QSpinBox | QDoubleSpinBox, *, narrow: bool = False) -> None:
        spin.setButtonSymbols(QAbstractSpinBox.ButtonSymbols.NoButtons)
        spin.setMinimumHeight(28)
        if narrow:
            spin.setMaximumWidth(132)
        else:
            spin.setMaximumWidth(172)

    def _style_combo(self, combo: QComboBox, *, narrow: bool = False) -> None:
        combo.setMinimumHeight(28)
        combo.setEditable(False)
        combo.setMaximumWidth(132 if narrow else 172)

    def _style_line_edit(self, line_edit: QLineEdit, *, wide: bool = False) -> None:
        line_edit.setMinimumHeight(28)
        line_edit.setMaximumWidth(420 if wide else 240)

    def _clear_grid(self) -> None:
        while self._grid.count():
            item = self._grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.deleteLater()

    def _label(self, text: str) -> QLabel:
        lab = QLabel(text)
        lab.setObjectName("BlockInnerLabel")
        return lab

    def _load_ui(self) -> None:
        self._studio_sync = None
        self._clear_grid()
        from dexia_robot_interface.ui.studio_block_ui import try_load_studio_block

        if try_load_studio_block(self):
            self._title.setText(block_title(self._data))
            self._apply_logic_title_visibility()
            return
        t = str(self._data.get("type", ""))
        if t == "move":
            for i in range(6):
                lab = self._label(f"j{i + 1}")
                sp = QDoubleSpinBox()
                sp.setObjectName("BlockSpin")
                sp.setRange(-6.5, 6.5)
                sp.setDecimals(4)
                sp.setSingleStep(0.01)
                sp.setMinimumWidth(72)
                self._style_spin(sp, narrow=True)
                joints = self._data.get("joints")
                if isinstance(joints, list) and len(joints) > i:
                    sp.setValue(float(joints[i]))
                sp.valueChanged.connect(self._emit_changed)
                self._grid.addWidget(lab, i // 3, (i % 3) * 2)
                self._grid.addWidget(sp, i // 3, (i % 3) * 2 + 1)
                self._widgets[f"j{i}"] = sp
        elif t == "pose":
            labels = ["x (m)", "y (m)", "z (m)", "roll", "pitch", "yaw"]
            pose = self._data.get("pose")
            for i, lb in enumerate(labels):
                lab = self._label(lb)
                sp = QDoubleSpinBox()
                sp.setObjectName("BlockSpin")
                sp.setRange(-3.0, 3.0)
                sp.setDecimals(4)
                self._style_spin(sp, narrow=True)
                if isinstance(pose, list) and len(pose) > i:
                    sp.setValue(float(pose[i]))
                sp.valueChanged.connect(self._emit_changed)
                self._grid.addWidget(lab, i // 3, (i % 3) * 2)
                self._grid.addWidget(sp, i // 3, (i % 3) * 2 + 1)
                self._widgets[f"p{i}"] = sp
        elif t == "gripper":
            lab = self._label("State")
            cb = QComboBox()
            cb.setObjectName("BlockCombo")
            cb.addItems(["open", "close"])
            self._style_combo(cb, narrow=True)
            st = str(self._data.get("state", "open"))
            cb.setCurrentText(st if st in ("open", "close") else "open")
            cb.currentTextChanged.connect(self._emit_changed)
            self._grid.addWidget(lab, 0, 0)
            self._grid.addWidget(cb, 0, 1)
            self._widgets["grip"] = cb
        elif t == "wait":
            lab = self._label("seconds")
            sp = QDoubleSpinBox()
            sp.setObjectName("BlockSpin")
            sp.setRange(0.0, 3600.0)
            sp.setDecimals(3)
            self._style_spin(sp, narrow=True)
            sp.setValue(float(self._data.get("duration", 1.0)))
            sp.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(lab, 0, 0)
            self._grid.addWidget(sp, 0, 1)
            self._widgets["dur"] = sp
        elif t == "comment":
            le = QLineEdit()
            le.setObjectName("BlockLineEdit")
            le.setText(str(self._data.get("text", "")))
            self._style_line_edit(le, wide=True)
            le.textChanged.connect(self._emit_changed)
            self._grid.addWidget(le, 0, 0, 1, 2)
            self._widgets["cmt"] = le
        elif t == "conveyor":
            self._grid.addWidget(self._label("Conveyor"), 0, 0)
            sp_id = QSpinBox()
            sp_id.setObjectName("BlockSpin")
            sp_id.setRange(1, 99)
            self._style_spin(sp_id, narrow=True)
            sp_id.setValue(int(self._data.get("conveyor_id", 1)))
            sp_id.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(sp_id, 0, 1)
            self._widgets["cv_id"] = sp_id
            self._grid.addWidget(self._label("Speed %"), 1, 0)
            sp_sp = QSpinBox()
            sp_sp.setObjectName("BlockSpin")
            sp_sp.setRange(0, 100)
            self._style_spin(sp_sp, narrow=True)
            sp_sp.setValue(int(self._data.get("speed_percent", 100)))
            sp_sp.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(sp_sp, 1, 1)
            self._widgets["cv_sp"] = sp_sp
            self._grid.addWidget(self._label("Direction"), 2, 0)
            cb = QComboBox()
            cb.setObjectName("BlockCombo")
            cb.addItems(["forward", "reverse"])
            self._style_combo(cb, narrow=True)
            cb.setCurrentText(str(self._data.get("direction", "forward")))
            cb.currentTextChanged.connect(self._emit_changed)
            self._grid.addWidget(cb, 2, 1)
            self._widgets["cv_dir"] = cb
        elif t == "logic_compare_math":
            self._title.hide()
            ls = QDoubleSpinBox()
            ls.setObjectName("BlockSpin")
            ls.setRange(-1e9, 1e9)
            self._style_spin(ls, narrow=True)
            ls.setValue(float(self._data.get("left", 0.0)))
            ls.valueChanged.connect(self._emit_changed)
            cb = QComboBox()
            cb.setObjectName("BlockCombo")
            cb.addItems(["=", "≠", "<", "≤", ">", "≥"])
            self._style_combo(cb, narrow=True)
            op = str(self._data.get("op", "="))
            if op in ("!=",):
                op = "≠"
            cb.setCurrentText(op if op in ["=", "≠", "<", "≤", ">", "≥"] else "=")
            cb.currentTextChanged.connect(self._emit_changed)
            rs = QDoubleSpinBox()
            rs.setObjectName("BlockSpin")
            rs.setRange(-1e9, 1e9)
            self._style_spin(rs, narrow=True)
            rs.setValue(float(self._data.get("right", 0.0)))
            rs.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(ls, 0, 0)
            self._grid.addWidget(cb, 0, 1)
            self._grid.addWidget(rs, 0, 2)
            self._widgets["lcm_l"] = ls
            self._widgets["lcm_op"] = cb
            self._widgets["lcm_r"] = rs
        elif t == "logic_compare_bool":
            self._title.hide()
            ls = QDoubleSpinBox()
            ls.setObjectName("BlockSpin")
            ls.setRange(0.0, 1.0)
            ls.setDecimals(0)
            self._style_spin(ls, narrow=True)
            ls.setValue(float(self._data.get("left", 1.0)))
            ls.valueChanged.connect(self._emit_changed)
            cb = QComboBox()
            cb.setObjectName("BlockCombo")
            cb.addItems(["and", "or"])
            self._style_combo(cb, narrow=True)
            cb.setCurrentText(str(self._data.get("op", "and")))
            cb.currentTextChanged.connect(self._emit_changed)
            rs = QDoubleSpinBox()
            rs.setObjectName("BlockSpin")
            rs.setRange(0.0, 1.0)
            rs.setDecimals(0)
            self._style_spin(rs, narrow=True)
            rs.setValue(float(self._data.get("right", 1.0)))
            rs.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(ls, 0, 0)
            self._grid.addWidget(cb, 0, 1)
            self._grid.addWidget(rs, 0, 2)
            self._widgets["lcb_l"] = ls
            self._widgets["lcb_op"] = cb
            self._widgets["lcb_r"] = rs
        elif t == "logic_not":
            self._title.hide()
            self._grid.addWidget(self._label("not"), 0, 0)
            sp = QDoubleSpinBox()
            sp.setObjectName("BlockSpin")
            sp.setRange(0.0, 1.0)
            sp.setDecimals(0)
            self._style_spin(sp, narrow=True)
            sp.setValue(float(self._data.get("value", 1.0)))
            sp.valueChanged.connect(self._emit_changed)
            self._grid.addWidget(sp, 0, 1)
            self._widgets["ln_v"] = sp
        elif t == "logic_bool_const":
            self._title.hide()
            cb = QComboBox()
            cb.setObjectName("BlockCombo")
            cb.addItems(["true", "false"])
            self._style_combo(cb, narrow=True)
            cb.setCurrentText(str(self._data.get("value", "true")))
            cb.currentTextChanged.connect(self._emit_changed)
            self._grid.addWidget(cb, 0, 0, 1, 2)
            self._widgets["lbc"] = cb
        elif t == "logic_null":
            self._title.hide()
            lab = QLabel("null")
            lab.setObjectName("BlockTitle")
            self._grid.addWidget(lab, 0, 0, 1, 2)
        elif t == "logic_ternary":
            self._title.hide()
            for row, key, lab in (
                (0, "test", "test"),
                (1, "if_true", "if true"),
                (2, "if_false", "if false"),
            ):
                self._grid.addWidget(self._label(lab), row, 0)
                le = QLineEdit()
                le.setObjectName("BlockLineEdit")
                le.setText(str(self._data.get(key, "")))
                self._style_line_edit(le)
                le.textChanged.connect(self._emit_changed)
                self._grid.addWidget(le, row, 1)
                self._widgets[f"lt_{key}"] = le
        self._title.setText(block_title(self._data))
        self._apply_logic_title_visibility()

    def _sync_from_ui(self) -> None:
        sync = getattr(self, "_studio_sync", None)
        if sync is not None:
            sync()
            return
        t = str(self._data.get("type", ""))
        if t == "move":
            joints = [float(self._widgets[f"j{i}"].value()) for i in range(6)]
            self._data["joints"] = joints
        elif t == "pose":
            pose = [float(self._widgets[f"p{i}"].value()) for i in range(6)]
            self._data["pose"] = pose
        elif t == "gripper":
            self._data["state"] = self._widgets["grip"].currentText()
        elif t == "wait":
            self._data["duration"] = float(self._widgets["dur"].value())
        elif t == "comment":
            self._data["text"] = self._widgets["cmt"].text()
        elif t == "conveyor":
            self._data["conveyor_id"] = int(self._widgets["cv_id"].value())
            self._data["speed_percent"] = int(self._widgets["cv_sp"].value())
            self._data["direction"] = self._widgets["cv_dir"].currentText()
        elif t == "logic_compare_math":
            self._data["left"] = float(self._widgets["lcm_l"].value())
            self._data["op"] = self._widgets["lcm_op"].currentText()
            self._data["right"] = float(self._widgets["lcm_r"].value())
        elif t == "logic_compare_bool":
            self._data["left"] = float(self._widgets["lcb_l"].value())
            self._data["op"] = self._widgets["lcb_op"].currentText()
            self._data["right"] = float(self._widgets["lcb_r"].value())
        elif t == "logic_not":
            self._data["value"] = float(self._widgets["ln_v"].value())
        elif t == "logic_bool_const":
            self._data["value"] = self._widgets["lbc"].currentText()
        elif t == "logic_ternary":
            self._data["test"] = self._widgets["lt_test"].text()
            self._data["if_true"] = self._widgets["lt_if_true"].text()
            self._data["if_false"] = self._widgets["lt_if_false"].text()

    def _apply_logic_title_visibility(self) -> None:
        t = str(self._data.get("type", ""))
        lay = self.layout()
        if not isinstance(lay, QVBoxLayout):
            return
        if t in (
            "logic_compare_math",
            "logic_compare_bool",
            "logic_not",
            "logic_bool_const",
            "logic_null",
        ):
            lay.setContentsMargins(18, 8, 16, 8)
            self.setMinimumHeight(40)
        elif t == "logic_ternary":
            lay.setContentsMargins(14, int(10 + _NOTCH_D), 14, int(10 + _TAB_H))
            self.setMinimumHeight(120)
        elif not t.startswith("logic_"):
            if sbk.is_horizontal_type(t):
                return
            lay.setContentsMargins(
                14,
                int(10 + _NOTCH_D),
                14,
                int(10 + _TAB_H),
            )
            self.setMinimumHeight(0)

    def _emit_changed(self, *_args: Any) -> None:
        self._sync_from_ui()
        self._title.setText(block_title(self._data))
        self.data_changed.emit()


class BlockCategoryList(QListWidget):
    """Catégories avec carré coloré (icône) + texte."""

    category_changed = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockCategoryList")
        self.setFixedWidth(152)
        self.setSpacing(0)
        self.setIconSize(QSize(8, 22))
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        is_light = saved_theme_mode() == THEME_LIGHT
        fg = QColor("#272767") if is_light else QColor("#dce0ee")
        for key, label, color in CATEGORIES:
            item = QListWidgetItem(label)
            item.setData(Qt.ItemDataRole.UserRole, key)
            item.setIcon(_category_color_icon(color))
            item.setForeground(QBrush(fg))
            self.addItem(item)
        arm_idx = next(i for i, c in enumerate(CATEGORIES) if c[0] == "arm")
        self.setCurrentRow(arm_idx)
        self.currentItemChanged.connect(self._on_item_changed)

    def _on_item_changed(
        self,
        current: QListWidgetItem | None,
        _previous: QListWidgetItem | None,
    ) -> None:
        if current is None:
            return
        key = current.data(Qt.ItemDataRole.UserRole)
        if key:
            self.category_changed.emit(str(key))

    def current_category_key(self) -> str:
        row = self.currentRow()
        if row < 0:
            return "arm"
        item = self.item(row)
        return str(item.data(Qt.ItemDataRole.UserRole)) if item else "arm"


class BlockPaletteList(QListWidget):
    """Palette DEXIA BLOCKS : aperçu coloré, glisser-déposer ou clic pour ajouter au workspace."""

    block_chosen = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockPaletteList")
        self.setDragEnabled(True)
        self.setDragDropMode(QAbstractItemView.DragOnly)
        self.setSelectionMode(QAbstractItemView.SingleSelection)
        self.setDefaultDropAction(Qt.DropAction.CopyAction)
        self.setSpacing(6)
        self.setMinimumWidth(236)
        self.setIconSize(QSize(228, 46))
        self._category_key = "arm"
        self.itemClicked.connect(self._on_item_clicked)

    def _on_item_clicked(self, item: QListWidgetItem) -> None:
        key = item.data(Qt.ItemDataRole.UserRole)
        if key is None or not item.flags() & Qt.ItemFlag.ItemIsDragEnabled:
            return
        self.block_chosen.emit(str(key))

    def set_category(self, key: str) -> None:
        self._category_key = key
        self.clear()
        kinds = BLOCKS_BY_CATEGORY.get(key, [])
        for kind in kinds:
            label = BLOCK_LABELS.get(kind, kind)
            item = QListWidgetItem(label)
            item.setData(Qt.ItemDataRole.UserRole, kind)
            item.setIcon(palette_block_icon(kind))
            item.setSizeHint(QSize(234, 54))
            self.addItem(item)
        if self.count() == 0:
            item = QListWidgetItem("(No blocks in this category)")
            item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsDragEnabled)
            self.addItem(item)

    def startDrag(self, supportedActions: Qt.DropAction) -> None:  # noqa: N802
        item = self.currentItem()
        if item is None or not item.flags() & Qt.ItemFlag.ItemIsDragEnabled:
            return
        key = item.data(Qt.ItemDataRole.UserRole)
        if key is None:
            return
        mime = QMimeData()
        mime.setData(MIME_BLOCK, QByteArray(str(key).encode("utf-8")))
        drag = QDrag(self)
        drag.setMimeData(mime)
        drag.exec(Qt.DropAction.CopyAction)


class ProgramFlowList(QListWidget):
    program_changed = Signal()
    _BASE_ZOOM = 0.76

    def __init__(self, parent: QWidget | None = None, nested: bool = False) -> None:
        super().__init__(parent)
        self._nested = nested
        self.setObjectName("ProgramFlowList")
        self.setFrameShape(QFrame.Shape.NoFrame)
        self.viewport().setAutoFillBackground(False)
        self.setDragDropMode(QAbstractItemView.DragDrop)
        self.setDefaultDropAction(Qt.DropAction.MoveAction)
        self.setSelectionMode(QAbstractItemView.SingleSelection)
        self.setSpacing(6 if nested else 7)
        self.setAcceptDrops(True)
        self.viewport().setAcceptDrops(True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setVerticalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.setHorizontalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        self.setAutoScroll(True)
        self.setAutoScrollMargin(28)
        if not nested:
            # Free workspace mode: blocks can be placed anywhere like a puzzle canvas.
            self.setViewMode(QListView.ViewMode.IconMode)
            self.setMovement(QListView.Movement.Free)
            self.setWrapping(False)
            self.setDragEnabled(True)
            self.setDropIndicatorShown(True)
            self.setResizeMode(QListView.ResizeMode.Adjust)
            self.setDragDropMode(QAbstractItemView.DragDropMode.InternalMove)
            self.setGridSize(QSize(240, 84))
        # Cible ~0,75 : blocs compacts comme Niryo Studio (réglable avec +/−)
        self._zoom = 0.76
        self._zoom_anim = QVariantAnimation(self)
        self._zoom_anim.setDuration(150)
        self._zoom_anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._zoom_anim.valueChanged.connect(self._on_zoom_anim_changed)
        self.setStyleSheet(
            """
            QListWidget {
                background: transparent;
                border: none;
            }
            """
        )

    def _on_zoom_anim_changed(self, value) -> None:
        try:
            self._set_zoom_immediate(float(value))
        except (TypeError, ValueError):
            return

    def _set_zoom_immediate(self, z: float) -> None:
        self._zoom = max(0.5, min(1.62, z))
        self._apply_zoom_font()

    def _animate_zoom_to(self, z: float) -> None:
        target = max(0.5, min(1.62, z))
        if abs(target - self._zoom) < 0.001:
            return
        if self._zoom_anim.state() == QAbstractAnimation.State.Running:
            self._zoom_anim.stop()
        self._zoom_anim.setStartValue(self._zoom)
        self._zoom_anim.setEndValue(target)
        self._zoom_anim.start()

    def keyPressEvent(self, event: QKeyEvent) -> None:  # noqa: N802
        if event.key() == Qt.Key.Key_Delete:
            self.delete_selected_row()
            event.accept()
            return
        super().keyPressEvent(event)

    def delete_selected_row(self) -> None:
        row = self.currentRow()
        if row < 0:
            return
        self.takeItem(row)
        self.program_changed.emit()

    def _apply_zoom_font(self) -> None:
        """Police ~11px à l’échelle 1 ; tailles de ligne plafonnées pour éviter les « barres » géantes."""
        pt = 11.0 * self._zoom
        app = QApplication.instance()
        base = QFont(app.font() if app is not None else self.font())
        base.setPointSizeF(max(8.25, min(13.0, pt)))
        self.setFont(base)
        z = float(self._zoom)
        # Scale items around the original default zoom so + / - is clearly visible.
        scale = max(0.58, min(2.25, z / self._BASE_ZOOM))
        floor_w, floor_h = int(160 * z), int(34 * z)
        cap_w, cap_h = int(420 * z), int(580 * z)
        for i in range(self.count()):
            w = self.itemWidget(self.item(i))
            if w is None:
                continue
            w.setFont(base)
            for child in w.findChildren(QWidget):
                child.setFont(base)
            w.updateGeometry()
            sh = w.sizeHint()
            rw, rh = int(sh.width() * scale), int(sh.height() * scale)
            if not self._nested:
                rw = min(max(rw, floor_w), cap_w)
                rh = min(max(rh, floor_h), cap_h)
            else:
                rw = max(rw, floor_w)
                rh = max(rh, floor_h)
            self.item(i).setSizeHint(QSize(rw, rh))
        self.viewport().update()

    def zoom_factor(self) -> float:
        return self._zoom

    def set_zoom_factor(self, z: float) -> None:
        self._animate_zoom_to(z)

    def zoom_in(self) -> None:
        self._animate_zoom_to(self._zoom * 1.12)

    def zoom_out(self) -> None:
        self._animate_zoom_to(self._zoom / 1.12)

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:
        if event.mimeData().hasFormat(MIME_BLOCK) or event.source() == self:
            event.acceptProposedAction()
        else:
            super().dragEnterEvent(event)

    def dragMoveEvent(self, event: QDragMoveEvent) -> None:
        if event.mimeData().hasFormat(MIME_BLOCK) or event.source() == self:
            event.acceptProposedAction()
        else:
            super().dragMoveEvent(event)

    def dropEvent(self, event: QDropEvent) -> None:
        if event.mimeData().hasFormat(MIME_BLOCK):
            raw = bytes(event.mimeData().data(MIME_BLOCK)).decode("utf-8")
            it = self._append_block(raw)
            if not self._nested and it is not None:
                posf = event.position() if hasattr(event, "position") else QPointF(event.pos())
                pos = posf.toPoint()
                idx = self.indexFromItem(it)
                if idx.isValid():
                    self.setPositionForIndex(QPoint(max(0, pos.x() - 28), max(0, pos.y() - 18)), idx)
            event.acceptProposedAction()
            self.program_changed.emit()
            return
        super().dropEvent(event)
        self.program_changed.emit()

    def _append_block(self, kind: str) -> QListWidgetItem:
        data = default_block_dict(kind)
        return self._add_item_with_editor(data)

    def _sorted_items_for_execution(self) -> list[QListWidgetItem]:
        """Execution follows visual order in free workspace (top->bottom then left->right)."""
        if self._nested:
            return [self.item(i) for i in range(self.count())]
        items = [self.item(i) for i in range(self.count())]
        items.sort(key=lambda it: (self.visualItemRect(it).top(), self.visualItemRect(it).left()))
        return items

    def _make_editor(self, data: dict[str, Any]) -> QWidget:
        t = str(data.get("type", ""))
        if t == "loop":
            return LoopBlockEditor(data)
        if t in ("loop_while", "loop_for", "loop_for_each"):
            from dexia_robot_interface.ui.loop_variants import LoopVariantEditor

            return LoopVariantEditor(data)
        if t in ("func_create", "func_create_return"):
            from dexia_robot_interface.ui.function_block_editor import FunctionCreateEditor

            return FunctionCreateEditor(data)
        if t == "logic_if":
            from dexia_robot_interface.ui.logic_block_editors import LogicIfBlockEditor

            return LogicIfBlockEditor(data)
        if t == "logic_try":
            from dexia_robot_interface.ui.logic_block_editors import LogicTryBlockEditor

            return LogicTryBlockEditor(data)
        return BlockEditorWidget(data)

    def _add_item_with_editor(self, data: dict[str, Any]) -> QListWidgetItem:
        editor = self._make_editor(data)
        item = QListWidgetItem()
        item.setSizeHint(editor.sizeHint())
        self.addItem(item)
        self.setItemWidget(item, editor)
        editor.data_changed.connect(self.program_changed.emit)
        self._apply_zoom_font()
        return item

    def refresh_item_height_for_editor(self, editor: QWidget) -> None:
        z = float(self._zoom)
        scale = max(0.58, min(2.25, z / self._BASE_ZOOM))
        floor_w, floor_h = int(160 * z), int(34 * z)
        cap_w, cap_h = int(420 * z), int(580 * z)
        for i in range(self.count()):
            it = self.item(i)
            if self.itemWidget(it) == editor:
                editor.updateGeometry()
                sh = editor.sizeHint()
                sw, shh = int(sh.width() * scale), int(sh.height() * scale)
                if self._nested:
                    rw, rh = max(sw, floor_w), max(shh, floor_h)
                else:
                    rw = min(max(sw, floor_w), cap_w)
                    rh = min(max(shh, floor_h), cap_h)
                it.setSizeHint(QSize(rw, rh))
                pl = self.parentWidget()
                while pl is not None and type(pl).__name__ not in (
                    "LoopBlockEditor",
                    "LoopVariantEditor",
                    "FunctionCreateEditor",
                    "LogicIfBlockEditor",
                    "LogicTryBlockEditor",
                ):
                    pl = pl.parentWidget()
                if pl is not None and type(pl).__name__ in (
                    "LoopBlockEditor",
                    "LoopVariantEditor",
                    "FunctionCreateEditor",
                    "LogicIfBlockEditor",
                    "LogicTryBlockEditor",
                ):
                    pl.updateGeometry()
                    w = pl.parentWidget()
                    while w is not None and not isinstance(w, ProgramFlowList):
                        w = w.parentWidget()
                    if isinstance(w, ProgramFlowList):
                        w.refresh_item_height_for_editor(pl)
                return

    def add_block_from_kind(self, kind: str) -> None:
        self._append_block(kind)
        self.program_changed.emit()

    def append_block_data(self, data: dict[str, Any], *, emit: bool = True) -> None:
        self._add_item_with_editor(dict(data))
        if emit:
            self.program_changed.emit()

    def mousePressEvent(self, event) -> None:  # noqa: N802
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:  # noqa: N802
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:  # noqa: N802
        super().mouseReleaseEvent(event)
        if not self._nested:
            self.program_changed.emit()

    def leaveEvent(self, event) -> None:  # noqa: N802
        super().leaveEvent(event)

    def clear_program(self) -> None:
        self.clear()
        self.program_changed.emit()

    def to_program_list(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for item in self._sorted_items_for_execution():
            w = self.itemWidget(item)
            if w is not None and hasattr(w, "data") and callable(w.data):
                out.append(w.data())
        return out

    def load_program_list(self, program: list[dict[str, Any]]) -> None:
        self.clear()
        for step in program:
            editor = self._make_editor(dict(step))
            item = QListWidgetItem()
            item.setSizeHint(editor.sizeHint())
            self.addItem(item)
            self.setItemWidget(item, editor)
            editor.data_changed.connect(self.program_changed.emit)
        self._apply_zoom_font()
        self.program_changed.emit()


class LoopBlockEditor(QFrame):
    """Bloc C « repeat » façon Blockly : encoche + languette + zone intérieure (trou)."""

    data_changed = Signal()

    def __init__(self, data: dict[str, Any], parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._data = dict(data)
        self.setObjectName("LoopBlockEditor")
        self.setAutoFillBackground(False)
        self.setMinimumWidth(300)
        self._count = QSpinBox()
        self._count.setObjectName("BlockSpin")
        self._count.setRange(1, 1000)
        self._count.setValue(int(self._data.get("count", 2)))
        self._count.valueChanged.connect(self._emit_changed)

        head = QHBoxLayout()
        head.setSpacing(8)
        lab_repeat = QLabel("Repeat")
        lab_repeat.setObjectName("BlockTitle")
        lab_times = QLabel("times")
        lab_times.setObjectName("BlockInnerLabel")
        head.addWidget(lab_repeat)
        head.addWidget(self._count, 0)
        head.addWidget(lab_times)
        head.addStretch(1)

        self._nested = ProgramFlowList(nested=True)
        self._nested.program_changed.connect(self._on_nested_changed)

        nest_wrap = QWidget()
        nest_wrap.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        nest_l = QVBoxLayout(nest_wrap)
        nest_l.setContentsMargins(int(_LOOP_RAIL_W + 4), 0, 0, 0)
        nest_l.setSpacing(0)
        nest_l.addWidget(self._nested)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(
            12,
            int(8 + _NOTCH_D),
            12,
            int(8 + _TAB_H),
        )
        layout.setSpacing(6)
        layout.addLayout(head)
        layout.addWidget(nest_wrap, 1)

        self._load_nested_steps()
        QTimer.singleShot(0, self._resize_in_parent_list)

    def _emit_changed(self, *_args: Any) -> None:
        self.data_changed.emit()
        self._resize_in_parent_list()

    def _on_nested_changed(self) -> None:
        self.data_changed.emit()
        self.updateGeometry()
        w = self.parentWidget()
        while w is not None and not isinstance(w, ProgramFlowList):
            w = w.parentWidget()
        if isinstance(w, ProgramFlowList):
            w.refresh_item_height_for_editor(self)

    def _resize_in_parent_list(self) -> None:
        self.updateGeometry()
        w = self.parentWidget()
        while w is not None and not isinstance(w, ProgramFlowList):
            w = w.parentWidget()
        if isinstance(w, ProgramFlowList):
            w.refresh_item_height_for_editor(self)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = float(self.width()), float(self.height())
        if w < 8 or h < 8:
            return
        path = _c_loop_block_path(
            w,
            h,
            _LOOP_HEAD_H,
            _LOOP_FOOT_H,
            _LOOP_RAIL_W,
        )
        if path.isEmpty():
            path = _puzzle_block_path(w, h)
        fill = _niryo_fill_color(self._data)
        p.fillPath(path, fill)
        edge = QColor(fill)
        edge = edge.darker(120)
        p.setPen(QPen(edge, 1.15))
        p.drawPath(path)

    def _load_nested_steps(self) -> None:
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
        self._data["type"] = "loop"
        self._data["count"] = int(self._count.value())
        self._data["steps"] = steps
        return dict(self._data)

    def set_data(self, data: dict[str, Any]) -> None:
        self._data = dict(data)
        self._count.setValue(int(self._data.get("count", 2)))
        self._load_nested_steps()

    def sizeHint(self) -> QSize:
        nested_h = int(_LOOP_SLOT_MIN)
        for i in range(self._nested.count()):
            it = self._nested.item(i)
            w = self._nested.itemWidget(it)
            if w is not None:
                nested_h += w.sizeHint().height() + self._nested.spacing()
        h = (
            int(_NOTCH_D + 8 + _LOOP_HEAD_H + 6)
            + nested_h
            + int(_LOOP_FOOT_H + _TAB_H + 10)
        )
        return QSize(max(300, self.minimumWidth()), h)


class BlockProgrammingPanel(QWidget):
    program_changed = Signal()

    _FLYOUT_WIDTH = 300

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockProgrammingPanel")
        self._flyout_open = False
        self._build()
        self._fly_anim = QPropertyAnimation(self._flyout_wrap, b"maximumWidth", self)
        self._fly_anim.setDuration(260)
        self._fly_anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        self._fly_anim.finished.connect(self._on_fly_anim_finished)
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)
        self._esc_shortcut = QShortcut(QKeySequence(Qt.Key.Key_Escape), self)
        self._esc_shortcut.activated.connect(self._close_flyout_if_open)

    def _build(self) -> None:
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        toolbox = QWidget()
        toolbox.setObjectName("BlockToolboxBar")
        tbl = QHBoxLayout(toolbox)
        tbl.setContentsMargins(0, 0, 0, 0)
        tbl.setSpacing(0)

        self._categories = BlockCategoryList()
        self._categories.category_changed.connect(self._on_category)
        self._categories.itemClicked.connect(lambda _item: self._open_flyout_animated())

        self._flyout_wrap = QFrame()
        self._flyout_wrap.setObjectName("BlockFlyoutPanel")
        self._flyout_wrap.setMinimumWidth(0)
        self._flyout_wrap.setMaximumWidth(0)
        self._flyout_wrap.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Expanding)

        palette_frame = QFrame()
        palette_frame.setObjectName("BlockPaletteFrame")
        palette_frame.setMinimumWidth(248)
        pv = QVBoxLayout(palette_frame)
        pv.setContentsMargins(10, 10, 10, 10)
        palette_head = QHBoxLayout()
        palette_head.setSpacing(8)
        ph_pix = dexia_logo_pixmap(28)
        if ph_pix is not None:
            ph_logo = QLabel()
            ph_logo.setPixmap(ph_pix)
            palette_head.addWidget(ph_logo)
        plab = QLabel("BLOCKS")
        plab.setObjectName("PaletteTitle")
        plab.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        palette_head.addWidget(plab)
        palette_head.addStretch(1)
        self._btn_flyout_close = QPushButton("×")
        self._btn_flyout_close.setObjectName("BlockFlyoutCloseBtn")
        self._btn_flyout_close.setFixedSize(28, 28)
        self._btn_flyout_close.setToolTip("Fermer la palette")
        self._btn_flyout_close.clicked.connect(self._close_flyout_animated)
        palette_head.addWidget(self._btn_flyout_close)
        pv.addLayout(palette_head)
        self._palette = BlockPaletteList()
        self._palette.set_category(self._categories.current_category_key())
        pv.addWidget(self._palette, 1)
        doc_title = QLabel("Documentation")
        doc_title.setObjectName("DocSectionTitle")
        pv.addWidget(doc_title)
        self._category_doc = QTextBrowser()
        self._category_doc.setObjectName("CategoryDocBrowser")
        self._category_doc.setOpenExternalLinks(False)
        self._category_doc.setMinimumHeight(140)
        self._category_doc.setMaximumHeight(240)
        self._update_category_documentation(self._categories.current_category_key())
        pv.addWidget(self._category_doc, 0)
        hint = QLabel(
            "Click a block or drag it into the workspace →  ·  "
            "Glissez depuis la palette ou double-cliquez pour ajouter."
        )
        hint.setWordWrap(True)
        hint.setObjectName("PaletteHintText")
        pv.addWidget(hint)
        quick = QHBoxLayout()
        for label, kind in (("+ Move joints", "move_joints"), ("+ Wait", "wait")):
            b = QPushButton(label)
            b.setObjectName("QuickBlockBtn")
            b.clicked.connect(lambda _=False, k=kind: self._quick_add(k))
            quick.addWidget(b)
        pv.addLayout(quick)

        fv = QVBoxLayout(self._flyout_wrap)
        fv.setContentsMargins(0, 0, 0, 0)
        fv.setSpacing(0)
        fv.addWidget(palette_frame, 1)

        tbl.addWidget(self._categories, 0)
        tbl.addWidget(self._flyout_wrap, 0)

        workspace_wrap = DotGridWorkspace()
        wv = QVBoxLayout(workspace_wrap)
        wv.setContentsMargins(14, 10, 14, 12)
        head_ws = QHBoxLayout()
        title = QLabel("Workspace")
        title.setObjectName("WorkspaceTitle")
        head_ws.addWidget(title)
        head_ws.addStretch(1)
        self._btn_center = QPushButton("⌖")
        self._btn_zoom_in = QPushButton("+")
        self._btn_zoom_out = QPushButton("−")
        self._btn_trash = QPushButton("🗑")
        for b, tip in (
            (self._btn_center, "Center workspace on blocks"),
            (self._btn_zoom_in, "Zoom in"),
            (self._btn_zoom_out, "Zoom out"),
        ):
            b.setObjectName("WorkspaceMiniBtn")
            b.setFixedSize(40, 40)
            b.setToolTip(tip)
        self._btn_trash.setObjectName("WorkspaceTrashBtn")
        self._btn_trash.setFixedSize(44, 44)
        self._btn_trash.setToolTip("Delete selected block (Del)")
        self._btn_center.clicked.connect(self.center_workspace)
        self._btn_zoom_in.clicked.connect(self.zoom_in)
        self._btn_zoom_out.clicked.connect(self.zoom_out)
        self._btn_trash.clicked.connect(self.delete_selected_block)
        head_ws.addWidget(self._btn_center)
        head_ws.addWidget(self._btn_zoom_in)
        head_ws.addWidget(self._btn_zoom_out)
        wv.addLayout(head_ws)

        self._flow = ProgramFlowList()
        self._flow.setMinimumWidth(280)
        self._flow.program_changed.connect(self.program_changed.emit)
        self._palette.block_chosen.connect(self._flow.add_block_from_kind)

        self._scroll = QScrollArea()
        self._scroll.setObjectName("BlockWorkspaceScroll")
        self._scroll.setWidgetResizable(True)
        self._scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self._scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self._scroll.setWidget(self._flow)
        wv.addWidget(self._scroll, 1)

        foot_ws = QHBoxLayout()
        foot_ws.addStretch(1)
        foot_ws.addWidget(self._btn_trash)
        wv.addLayout(foot_ws)

        layout.addWidget(toolbox, 0)
        layout.addWidget(workspace_wrap, 1)

        self._flyout_wrap.setVisible(False)
        self._btn_flyout_close.setEnabled(False)

    def _open_flyout_animated(self) -> None:
        """Ouvre le panneau latéral (même logique que Niryo : palette à côté des catégories)."""
        self._flyout_open = True
        self._flyout_wrap.setVisible(True)
        self._btn_flyout_close.setEnabled(True)
        cur = self._flyout_wrap.maximumWidth()
        if self._fly_anim.state() == QAbstractAnimation.State.Running:
            self._fly_anim.stop()
        self._fly_anim.setStartValue(cur)
        self._fly_anim.setEndValue(self._FLYOUT_WIDTH)
        self._fly_anim.start()

    def _close_flyout_animated(self) -> None:
        if not self._flyout_open and self._flyout_wrap.maximumWidth() == 0:
            return
        self._flyout_open = False
        if self._fly_anim.state() == QAbstractAnimation.State.Running:
            self._fly_anim.stop()
        self._fly_anim.setStartValue(self._flyout_wrap.maximumWidth())
        self._fly_anim.setEndValue(0)
        self._fly_anim.start()

    def _close_flyout_if_open(self) -> None:
        if self._flyout_open or self._flyout_wrap.maximumWidth() > 0:
            self._close_flyout_animated()

    def _on_fly_anim_finished(self) -> None:
        if self._flyout_wrap.maximumWidth() <= 1:
            self._flyout_wrap.setVisible(False)
            self._btn_flyout_close.setEnabled(False)
        else:
            self._flyout_wrap.setVisible(True)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:  # noqa: N802
        if event.type() != QEvent.Type.MouseButtonPress:
            return False
        if not self._flyout_open and self._flyout_wrap.maximumWidth() < 8:
            return False
        gp = event.globalPosition().toPoint()
        w_at = QApplication.widgetAt(gp)
        p = w_at
        while p is not None:
            if isinstance(p, (QMenu, QDialog, QMessageBox)):
                return False
            p = p.parentWidget()
        if self._global_point_in_block_toolbox(gp):
            return False
        self._close_flyout_animated()
        return False

    def _global_point_in_block_toolbox(self, gp: QPoint) -> bool:
        """True si le clic est sur la liste de catégories ou sur le flyout ouvert."""
        w_at = QApplication.widgetAt(gp)
        p: QObject | None = w_at
        while p is not None:
            if p is self._categories or p is self._flyout_wrap:
                return True
            if isinstance(p, QWidget) and (
                self._categories.isAncestorOf(p) or self._flyout_wrap.isAncestorOf(p)
            ):
                return True
            if isinstance(p, QWidget):
                p = p.parentWidget()
            else:
                break
        return False

    def _on_category(self, key: str) -> None:
        self._palette.set_category(key)
        self._update_category_documentation(key)

    def _update_category_documentation(self, category_key: str) -> None:
        self._category_doc.setHtml(category_documentation_html(category_key))

    def _quick_add(self, kind: str) -> None:
        self._flow.add_block_from_kind(kind)

    def center_workspace(self) -> None:
        self._flow.updateGeometry()
        hm = self._scroll.horizontalScrollBar()
        vm = self._scroll.verticalScrollBar()
        fw = max(self._flow.width(), self._flow.sizeHint().width())
        fh = max(self._flow.height(), self._flow.sizeHint().height())
        vp = self._scroll.viewport()
        hm.setValue(max(0, min(hm.maximum(), (fw - vp.width()) // 2)))
        vm.setValue(max(0, min(vm.maximum(), (fh - vp.height()) // 2)))

    def zoom_in(self) -> None:
        self._flow.zoom_in()

    def zoom_out(self) -> None:
        self._flow.zoom_out()

    def delete_selected_block(self) -> None:
        self._flow.delete_selected_row()

    def flow(self) -> ProgramFlowList:
        return self._flow
