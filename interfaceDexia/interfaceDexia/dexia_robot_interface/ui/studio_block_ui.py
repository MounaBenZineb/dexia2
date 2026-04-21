"""
Éditeurs grille pour les blocs « studio » (manuel DeXia) — évite d'encombrer block_programming.
"""

from __future__ import annotations

from typing import Any, Callable

from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QLabel,
    QLineEdit,
    QSpinBox,
    QVBoxLayout,
)

def _horizontal_margins(editor: Any) -> None:
    editor._title.hide()
    lay = editor.layout()
    if isinstance(lay, QVBoxLayout):
        lay.setContentsMargins(18, 8, 16, 8)
    editor.setMinimumHeight(40)


def _vertical_margins(editor: Any) -> None:
    editor._title.show()
    lay = editor.layout()
    if isinstance(lay, QVBoxLayout):
        from dexia_robot_interface.ui import block_programming as bp

        lay.setContentsMargins(
            14,
            int(10 + bp._NOTCH_D),
            14,
            int(10 + bp._TAB_H),
        )
    editor.setMinimumHeight(0)


def try_load_studio_block(editor: Any) -> bool:
    """Remplit la grille du BlockEditorWidget pour un type studio ; définit ``_studio_sync``."""
    t = str(editor._data.get("type", ""))
    d = editor._data
    editor._studio_sync = None
    g: QGridLayout = editor._grid

    def sync_wrap(fn: Callable[[], None]) -> None:
        def _s() -> None:
            fn()
            editor._data.update(d)

        editor._studio_sync = _s

    # ——— Loops ———
    if t == "loop_break":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["loop", "next"])
        cb.setCurrentText(str(d.get("target", "loop")))
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(cb, 0, 0, 1, 2)
        editor._widgets["lb_tgt"] = cb

        def sync_lb() -> None:
            d["target"] = cb.currentText()

        sync_wrap(sync_lb)
        return True

    # ——— Math ———
    if t == "math_number":
        _horizontal_margins(editor)
        sp = QDoubleSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(-1e9, 1e9)
        sp.setDecimals(6)
        sp.setValue(float(d.get("value", 0.0)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(sp, 0, 0, 1, 2)
        editor._widgets["mn_v"] = sp

        def sync_mn() -> None:
            d["value"] = float(sp.value())

        sync_wrap(sync_mn)
        return True

    if t == "math_arith":
        _horizontal_margins(editor)
        la = QDoubleSpinBox()
        la.setObjectName("BlockSpin")
        la.setRange(-1e9, 1e9)
        la.setValue(float(d.get("left", 0.0)))
        la.valueChanged.connect(editor._emit_changed)
        op = QComboBox()
        op.setObjectName("BlockCombo")
        op.addItems(["+", "-", "×", "÷", "^"])
        cur = str(d.get("op", "+"))
        if cur in ("*", "x"):
            cur = "×"
        if cur == "/":
            cur = "÷"
        op.setCurrentText(cur if cur in ["+", "-", "×", "÷", "^"] else "+")
        op.currentTextChanged.connect(editor._emit_changed)
        rb = QDoubleSpinBox()
        rb.setObjectName("BlockSpin")
        rb.setRange(-1e9, 1e9)
        rb.setValue(float(d.get("right", 0.0)))
        rb.valueChanged.connect(editor._emit_changed)
        g.addWidget(la, 0, 0)
        g.addWidget(op, 0, 1)
        g.addWidget(rb, 0, 2)
        editor._widgets["ma_l"] = la
        editor._widgets["ma_op"] = op
        editor._widgets["ma_r"] = rb

        def sync_ma() -> None:
            o = op.currentText()
            d["left"] = float(la.value())
            d["op"] = o
            d["right"] = float(rb.value())

        sync_wrap(sync_ma)
        return True

    if t == "math_check":
        _horizontal_margins(editor)
        va = QDoubleSpinBox()
        va.setObjectName("BlockSpin")
        va.setRange(-1e9, 1e9)
        va.setValue(float(d.get("value", 0.0)))
        va.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("is"), 0, 0)
        ck = QComboBox()
        ck.setObjectName("BlockCombo")
        ck.addItems(
            ["even", "odd", "prime", "whole", "positive", "negative", "divisible by"]
        )
        ck.setCurrentText(str(d.get("check", "even")))
        ck.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(ck, 0, 1)
        g.addWidget(va, 0, 2)
        editor._widgets["mc_v"] = va
        editor._widgets["mc_ck"] = ck

        def sync_mc() -> None:
            d["check"] = ck.currentText()
            d["value"] = float(va.value())

        sync_wrap(sync_mc)
        return True

    if t == "math_round":
        _horizontal_margins(editor)
        md = QComboBox()
        md.setObjectName("BlockCombo")
        md.addItems(["round", "floor", "ceil"])
        md.setCurrentText(str(d.get("mode", "round")))
        md.currentTextChanged.connect(editor._emit_changed)
        va = QDoubleSpinBox()
        va.setObjectName("BlockSpin")
        va.setRange(-1e9, 1e9)
        va.setValue(float(d.get("value", 0.0)))
        va.valueChanged.connect(editor._emit_changed)
        g.addWidget(md, 0, 0)
        g.addWidget(va, 0, 1)
        editor._widgets["mr_m"] = md
        editor._widgets["mr_v"] = va

        def sync_mr() -> None:
            d["mode"] = md.currentText()
            d["value"] = float(va.value())

        sync_wrap(sync_mr)
        return True

    if t == "math_list_op":
        _horizontal_margins(editor)
        md = QComboBox()
        md.setObjectName("BlockCombo")
        md.addItems(
            ["sum", "min", "max", "average", "median", "modes", "std", "random item"]
        )
        md.setCurrentText(str(d.get("op", "sum")))
        md.currentTextChanged.connect(editor._emit_changed)
        le = QLineEdit()
        le.setObjectName("BlockLineEdit")
        le.setPlaceholderText("list id")
        le.setText(str(d.get("list_id", "")))
        le.textChanged.connect(editor._emit_changed)
        g.addWidget(md, 0, 0)
        g.addWidget(editor._label("of list"), 0, 1)
        g.addWidget(le, 0, 2)
        editor._widgets["mlo_op"] = md
        editor._widgets["mlo_id"] = le

        def sync_mlo() -> None:
            d["op"] = md.currentText()
            d["list_id"] = le.text()

        sync_wrap(sync_mlo)
        return True

    if t == "math_mod":
        _horizontal_margins(editor)
        a = QDoubleSpinBox()
        b = QDoubleSpinBox()
        for sp in (a, b):
            sp.setObjectName("BlockSpin")
            sp.setRange(-1e9, 1e9)
            sp.valueChanged.connect(editor._emit_changed)
        a.setValue(float(d.get("a", 0.0)))
        b.setValue(float(d.get("b", 1.0)))
        g.addWidget(editor._label("remainder"), 0, 0)
        g.addWidget(a, 0, 1)
        g.addWidget(editor._label("÷"), 0, 2)
        g.addWidget(b, 0, 3)
        editor._widgets["mm_a"] = a
        editor._widgets["mm_b"] = b

        def sync_mm() -> None:
            d["a"] = float(a.value())
            d["b"] = float(b.value())

        sync_wrap(sync_mm)
        return True

    if t == "math_constrain":
        _horizontal_margins(editor)
        v = QDoubleSpinBox()
        lo = QDoubleSpinBox()
        hi = QDoubleSpinBox()
        for sp in (v, lo, hi):
            sp.setObjectName("BlockSpin")
            sp.setRange(-1e9, 1e9)
            sp.valueChanged.connect(editor._emit_changed)
        v.setValue(float(d.get("value", 0.0)))
        lo.setValue(float(d.get("low", 0.0)))
        hi.setValue(float(d.get("high", 1.0)))
        g.addWidget(editor._label("constrain"), 0, 0)
        g.addWidget(v, 0, 1)
        g.addWidget(editor._label("low"), 0, 2)
        g.addWidget(lo, 0, 3)
        g.addWidget(editor._label("high"), 0, 4)
        g.addWidget(hi, 0, 5)
        editor._widgets["mcn_v"] = v
        editor._widgets["mcn_lo"] = lo
        editor._widgets["mcn_hi"] = hi

        def sync_mcn() -> None:
            d["value"] = float(v.value())
            d["low"] = float(lo.value())
            d["high"] = float(hi.value())

        sync_wrap(sync_mcn)
        return True

    if t == "math_random_int":
        _horizontal_margins(editor)
        a = QSpinBox()
        b = QSpinBox()
        a.setObjectName("BlockSpin")
        b.setObjectName("BlockSpin")
        a.setRange(-10_000_000, 10_000_000)
        b.setRange(-10_000_000, 10_000_000)
        a.setValue(int(d.get("a", 0)))
        b.setValue(int(d.get("b", 100)))
        a.valueChanged.connect(editor._emit_changed)
        b.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("from"), 0, 0)
        g.addWidget(a, 0, 1)
        g.addWidget(editor._label("to"), 0, 2)
        g.addWidget(b, 0, 3)
        editor._widgets["mri_a"] = a
        editor._widgets["mri_b"] = b

        def sync_mri() -> None:
            d["a"] = int(a.value())
            d["b"] = int(b.value())

        sync_wrap(sync_mri)
        return True

    # ——— Lists ———
    if t == "list_create_empty":
        _horizontal_margins(editor)
        lab = QLabel("create empty list")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_empty() -> None:
            pass

        sync_wrap(sync_empty)
        return True

    if t == "list_create_with":
        _vertical_margins(editor)
        g.addWidget(editor._label("item slots"), 0, 0)
        sp = QSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(1, 20)
        sp.setValue(int(d.get("count", 3)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(sp, 0, 1)
        editor._widgets["lcw_n"] = sp

        def sync_lcw() -> None:
            d["count"] = int(sp.value())

        sync_wrap(sync_lcw)
        return True

    if t == "list_repeat_item":
        _vertical_margins(editor)
        g.addWidget(editor._label("item"), 0, 0)
        le = QLineEdit()
        le.setObjectName("BlockLineEdit")
        le.setText(str(d.get("item", "0")))
        le.textChanged.connect(editor._emit_changed)
        g.addWidget(le, 0, 1)
        g.addWidget(editor._label("repeated"), 1, 0)
        sp = QSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(1, 10000)
        sp.setValue(int(d.get("times", 5)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(sp, 1, 1)
        editor._widgets["lri_it"] = le
        editor._widgets["lri_n"] = sp

        def sync_lri() -> None:
            d["item"] = le.text()
            d["times"] = int(sp.value())

        sync_wrap(sync_lri)
        return True

    if t == "list_length":
        _horizontal_margins(editor)
        le = QLineEdit()
        le.setObjectName("BlockLineEdit")
        le.setPlaceholderText("list")
        le.setText(str(d.get("list_id", "")))
        le.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("length of"), 0, 0)
        g.addWidget(le, 0, 1)
        editor._widgets["ll_id"] = le

        def sync_ll() -> None:
            d["list_id"] = le.text()

        sync_wrap(sync_ll)
        return True

    if t == "list_is_empty":
        _horizontal_margins(editor)
        le = QLineEdit()
        le.setObjectName("BlockLineEdit")
        le.setText(str(d.get("list_id", "")))
        le.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("is empty"), 0, 0)
        g.addWidget(le, 0, 1)
        editor._widgets["lie_id"] = le

        def sync_lie() -> None:
            d["list_id"] = le.text()

        sync_wrap(sync_lie)
        return True

    if t == "list_index_of":
        _vertical_margins(editor)
        g.addWidget(editor._label("in list"), 0, 0)
        lid = QLineEdit()
        lid.setObjectName("BlockLineEdit")
        lid.setText(str(d.get("list_id", "")))
        lid.textChanged.connect(editor._emit_changed)
        g.addWidget(lid, 0, 1)
        g.addWidget(editor._label("find"), 1, 0)
        wh = QComboBox()
        wh.setObjectName("BlockCombo")
        wh.addItems(["first", "last"])
        wh.setCurrentText(str(d.get("which", "first")))
        wh.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(wh, 1, 1)
        g.addWidget(editor._label("occurrence of item"), 2, 0)
        it = QLineEdit()
        it.setObjectName("BlockLineEdit")
        it.setText(str(d.get("item", "")))
        it.textChanged.connect(editor._emit_changed)
        g.addWidget(it, 2, 1)
        editor._widgets["lio_l"] = lid
        editor._widgets["lio_w"] = wh
        editor._widgets["lio_i"] = it

        def sync_lio() -> None:
            d["list_id"] = lid.text()
            d["which"] = wh.currentText()
            d["item"] = it.text()

        sync_wrap(sync_lio)
        return True

    if t == "list_get":
        _horizontal_margins(editor)
        lid = QLineEdit()
        lid.setObjectName("BlockLineEdit")
        lid.setText(str(d.get("list_id", "")))
        lid.textChanged.connect(editor._emit_changed)
        act = QComboBox()
        act.setObjectName("BlockCombo")
        act.addItems(["get", "remove"])
        act.setCurrentText(str(d.get("action", "get")))
        act.currentTextChanged.connect(editor._emit_changed)
        idx = QSpinBox()
        idx.setObjectName("BlockSpin")
        idx.setRange(1, 100000)
        idx.setValue(int(d.get("index", 1)))
        idx.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("in list"), 0, 0)
        g.addWidget(lid, 0, 1)
        g.addWidget(act, 0, 2)
        g.addWidget(editor._label("#"), 0, 3)
        g.addWidget(idx, 0, 4)
        editor._widgets["lg_l"] = lid
        editor._widgets["lg_a"] = act
        editor._widgets["lg_i"] = idx

        def sync_lg() -> None:
            d["list_id"] = lid.text()
            d["action"] = act.currentText()
            d["index"] = int(idx.value())

        sync_wrap(sync_lg)
        return True

    if t == "list_set":
        _vertical_margins(editor)
        lid = QLineEdit()
        lid.setObjectName("BlockLineEdit")
        lid.setText(str(d.get("list_id", "")))
        lid.textChanged.connect(editor._emit_changed)
        idx = QSpinBox()
        idx.setObjectName("BlockSpin")
        idx.setRange(1, 100000)
        idx.setValue(int(d.get("index", 1)))
        idx.valueChanged.connect(editor._emit_changed)
        val = QLineEdit()
        val.setObjectName("BlockLineEdit")
        val.setText(str(d.get("value", "")))
        val.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("in list"), 0, 0)
        g.addWidget(lid, 0, 1)
        g.addWidget(editor._label("set #"), 1, 0)
        g.addWidget(idx, 1, 1)
        g.addWidget(editor._label("as"), 2, 0)
        g.addWidget(val, 2, 1)
        editor._widgets["ls_l"] = lid
        editor._widgets["ls_i"] = idx
        editor._widgets["ls_v"] = val

        def sync_ls() -> None:
            d["list_id"] = lid.text()
            d["index"] = int(idx.value())
            d["value"] = val.text()

        sync_wrap(sync_ls)
        return True

    if t == "list_sub":
        _vertical_margins(editor)
        lid = QLineEdit()
        lid.setObjectName("BlockLineEdit")
        lid.setText(str(d.get("list_id", "")))
        lid.textChanged.connect(editor._emit_changed)
        f = QSpinBox()
        t0 = QSpinBox()
        f.setObjectName("BlockSpin")
        t0.setObjectName("BlockSpin")
        f.setRange(1, 100000)
        t0.setRange(1, 100000)
        f.setValue(int(d.get("from_i", 1)))
        t0.setValue(int(d.get("to_i", 2)))
        f.valueChanged.connect(editor._emit_changed)
        t0.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("in list"), 0, 0)
        g.addWidget(lid, 0, 1)
        g.addWidget(editor._label("sub-list from #"), 1, 0)
        g.addWidget(f, 1, 1)
        g.addWidget(editor._label("to #"), 2, 0)
        g.addWidget(t0, 2, 1)
        editor._widgets["lsub_l"] = lid
        editor._widgets["lsub_f"] = f
        editor._widgets["lsub_t"] = t0

        def sync_lsub() -> None:
            d["list_id"] = lid.text()
            d["from_i"] = int(f.value())
            d["to_i"] = int(t0.value())

        sync_wrap(sync_lsub)
        return True

    if t == "list_sort":
        _horizontal_margins(editor)
        k = QComboBox()
        k.setObjectName("BlockCombo")
        k.addItems(["numeric", "alphabetic"])
        k.setCurrentText(str(d.get("kind", "numeric")))
        k.currentTextChanged.connect(editor._emit_changed)
        o = QComboBox()
        o.setObjectName("BlockCombo")
        o.addItems(["ascending", "descending"])
        o.setCurrentText(str(d.get("order", "ascending")))
        o.currentTextChanged.connect(editor._emit_changed)
        lid = QLineEdit()
        lid.setObjectName("BlockLineEdit")
        lid.setText(str(d.get("list_id", "")))
        lid.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("sort"), 0, 0)
        g.addWidget(k, 0, 1)
        g.addWidget(o, 0, 2)
        g.addWidget(lid, 0, 3)
        editor._widgets["lsrt_k"] = k
        editor._widgets["lsrt_o"] = o
        editor._widgets["lsrt_l"] = lid

        def sync_lsrt() -> None:
            d["kind"] = k.currentText()
            d["order"] = o.currentText()
            d["list_id"] = lid.text()

        sync_wrap(sync_lsrt)
        return True

    # ——— Variables ———
    if t == "var_set":
        _vertical_margins(editor)
        nm = QLineEdit()
        nm.setObjectName("BlockLineEdit")
        nm.setText(str(d.get("name", "var")))
        nm.textChanged.connect(editor._emit_changed)
        val = QLineEdit()
        val.setObjectName("BlockLineEdit")
        val.setText(str(d.get("value_expr", "0")))
        val.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("set"), 0, 0)
        g.addWidget(nm, 0, 1)
        g.addWidget(editor._label("to"), 1, 0)
        g.addWidget(val, 1, 1)
        editor._widgets["vs_n"] = nm
        editor._widgets["vs_v"] = val

        def sync_vs() -> None:
            d["name"] = nm.text()
            d["value_expr"] = val.text()

        sync_wrap(sync_vs)
        return True

    if t == "var_change":
        _vertical_margins(editor)
        nm = QLineEdit()
        nm.setObjectName("BlockLineEdit")
        nm.setText(str(d.get("name", "var")))
        nm.textChanged.connect(editor._emit_changed)
        sp = QDoubleSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(-1e9, 1e9)
        sp.setValue(float(d.get("delta", 1.0)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("change"), 0, 0)
        g.addWidget(nm, 0, 1)
        g.addWidget(editor._label("by"), 1, 0)
        g.addWidget(sp, 1, 1)
        editor._widgets["vc_n"] = nm
        editor._widgets["vc_d"] = sp

        def sync_vc() -> None:
            d["name"] = nm.text()
            d["delta"] = float(sp.value())

        sync_wrap(sync_vc)
        return True

    if t == "var_get":
        _horizontal_margins(editor)
        nm = QLineEdit()
        nm.setObjectName("BlockLineEdit")
        nm.setText(str(d.get("name", "var")))
        nm.textChanged.connect(editor._emit_changed)
        g.addWidget(nm, 0, 0, 1, 2)
        editor._widgets["vg_n"] = nm

        def sync_vg() -> None:
            d["name"] = nm.text()

        sync_wrap(sync_vg)
        return True

    # ——— Functions ———
    if t == "func_return":
        _horizontal_margins(editor)
        c = QLineEdit()
        c.setObjectName("BlockLineEdit")
        c.setText(str(d.get("condition", "true")))
        c.textChanged.connect(editor._emit_changed)
        v = QLineEdit()
        v.setObjectName("BlockLineEdit")
        v.setText(str(d.get("value", "0")))
        v.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("if"), 0, 0)
        g.addWidget(c, 0, 1)
        g.addWidget(editor._label("return"), 0, 2)
        g.addWidget(v, 0, 3)
        editor._widgets["fr_c"] = c
        editor._widgets["fr_v"] = v

        def sync_fr() -> None:
            d["condition"] = c.text()
            d["value"] = v.text()

        sync_wrap(sync_fr)
        return True

    if t == "func_call":
        _horizontal_margins(editor)
        nm = QLineEdit()
        nm.setObjectName("BlockLineEdit")
        nm.setText(str(d.get("name", "my_func")))
        nm.textChanged.connect(editor._emit_changed)
        g.addWidget(nm, 0, 0, 1, 2)
        editor._widgets["fc_n"] = nm

        def sync_fc() -> None:
            d["name"] = nm.text()

        sync_wrap(sync_fc)
        return True

    # ——— Utility ———
    if t == "util_breakpoint":
        _horizontal_margins(editor)
        lab = QLabel("Break Point")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_ub() -> None:
            pass

        sync_wrap(sync_ub)
        return True

    # ——— Arm ———
    if t == "arm_learning":
        _horizontal_margins(editor)
        md = QComboBox()
        md.setObjectName("BlockCombo")
        md.addItems(["Activate", "Deactivate"])
        md.setCurrentText(str(d.get("activate", "Activate")))
        md.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(md, 0, 0)
        g.addWidget(editor._label("learning mode"), 0, 1)
        editor._widgets["al_m"] = md

        def sync_al() -> None:
            d["activate"] = md.currentText()

        sync_wrap(sync_al)
        return True

    if t == "arm_speed":
        _horizontal_margins(editor)
        sp = QSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(1, 100)
        sp.setValue(int(d.get("percent", 100)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Set arm max. speed to"), 0, 0)
        g.addWidget(sp, 0, 1)
        g.addWidget(editor._label("%"), 0, 2)
        editor._widgets["as_p"] = sp

        def sync_as() -> None:
            d["percent"] = int(sp.value())

        sync_wrap(sync_as)
        return True

    # ——— Movement ———
    if t == "mov_joints_value":
        _horizontal_margins(editor)
        joints = d.get("joints")
        if not isinstance(joints, list) or len(joints) < 6:
            joints = [0.0] * 6
        for i in range(6):
            sp = QDoubleSpinBox()
            sp.setObjectName("BlockSpin")
            sp.setRange(-6.5, 6.5)
            sp.setDecimals(4)
            sp.setValue(float(joints[i]))
            sp.valueChanged.connect(editor._emit_changed)
            g.addWidget(editor._label(f"j{i + 1}"), 0, i * 2)
            g.addWidget(sp, 0, i * 2 + 1)
            editor._widgets[f"mjv{i}"] = sp

        def sync_mjv() -> None:
            d["joints"] = [float(editor._widgets[f"mjv{i}"].value()) for i in range(6)]

        sync_wrap(sync_mjv)
        return True

    if t == "mov_saved_pose":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["home", "rest", "custom"])
        pid = str(d.get("pose_id", "home"))
        cb.setCurrentText(pid if pid in ("home", "rest", "custom") else "home")
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(cb, 0, 0, 1, 2)
        editor._widgets["msp_p"] = cb

        def sync_msp() -> None:
            d["pose_id"] = cb.currentText()

        sync_wrap(sync_msp)
        return True

    if t == "mov_shift":
        _horizontal_margins(editor)
        mode = QComboBox()
        mode.setObjectName("BlockCombo")
        mode.addItems(["Standard", "Linear"])
        mode.setCurrentText(str(d.get("mode", "Standard")))
        mode.currentTextChanged.connect(editor._emit_changed)
        ax = QComboBox()
        ax.setObjectName("BlockCombo")
        ax.addItems(["AXIS_X", "AXIS_Y", "AXIS_Z", "ROLL", "PITCH", "YAW"])
        ax.setCurrentText(str(d.get("axis", "AXIS_X")))
        ax.currentTextChanged.connect(editor._emit_changed)
        delta = QDoubleSpinBox()
        delta.setObjectName("BlockSpin")
        delta.setRange(-10.0, 10.0)
        delta.setDecimals(4)
        delta.setValue(float(d.get("delta", 0.0)))
        delta.valueChanged.connect(editor._emit_changed)
        g.addWidget(mode, 0, 0)
        g.addWidget(editor._label("Shift"), 0, 1)
        g.addWidget(ax, 0, 2)
        g.addWidget(editor._label("by"), 0, 3)
        g.addWidget(delta, 0, 4)
        g.addWidget(editor._label("m (or rad)"), 0, 5)
        editor._widgets["msh_m"] = mode
        editor._widgets["msh_a"] = ax
        editor._widgets["msh_d"] = delta

        def sync_msh() -> None:
            d["mode"] = mode.currentText()
            d["axis"] = ax.currentText()
            d["delta"] = float(delta.value())

        sync_wrap(sync_msh)
        return True

    if t == "mov_pick":
        _horizontal_margins(editor)
        lab = QLabel("Pick from pose")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_mp() -> None:
            pass

        sync_wrap(sync_mp)
        return True

    if t == "mov_place":
        _horizontal_margins(editor)
        lab = QLabel("Place from pose")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_mpl() -> None:
            pass

        sync_wrap(sync_mpl)
        return True

    if t == "mov_trajectory":
        _vertical_margins(editor)
        sp = QDoubleSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(0.0, 10.0)
        sp.setDecimals(4)
        sp.setValue(float(d.get("smooth_m", 0.05)))
        sp.valueChanged.connect(editor._emit_changed)
        le = QLineEdit()
        le.setObjectName("BlockLineEdit")
        le.setPlaceholderText("waypoints JSON list")
        wp = d.get("waypoints")
        le.setText("" if wp is None else str(wp))
        le.textChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Move Trajectory — smooth (m)"), 0, 0)
        g.addWidget(sp, 0, 1)
        g.addWidget(le, 1, 0, 1, 2)
        editor._widgets["mt_s"] = sp
        editor._widgets["mt_w"] = le

        def sync_mt() -> None:
            d["smooth_m"] = float(sp.value())
            raw = le.text().strip()
            if raw:
                import json

                try:
                    d["waypoints"] = json.loads(raw)
                except json.JSONDecodeError:
                    d["waypoints"] = []
            else:
                d["waypoints"] = []

        sync_wrap(sync_mt)
        return True

    # ——— I/O ———
    if t == "io_get_pin":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["1A", "1B", "2A", "2B"])
        cb.setCurrentText(str(d.get("pin", "1A")))
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(cb, 0, 0)
        editor._widgets["igp_p"] = cb

        def sync_igp() -> None:
            d["pin"] = cb.currentText()

        sync_wrap(sync_igp)
        return True

    if t == "io_set_mode":
        _horizontal_margins(editor)
        pin = QComboBox()
        pin.setObjectName("BlockCombo")
        pin.addItems(["1A", "1B", "2A", "2B"])
        pin.setCurrentText(str(d.get("pin", "1A")))
        mode = QComboBox()
        mode.setObjectName("BlockCombo")
        mode.addItems(["INPUT", "OUTPUT"])
        mode.setCurrentText(str(d.get("mode", "INPUT")))
        pin.currentTextChanged.connect(editor._emit_changed)
        mode.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Set Pin"), 0, 0)
        g.addWidget(pin, 0, 1)
        g.addWidget(editor._label("to mode"), 0, 2)
        g.addWidget(mode, 0, 3)
        editor._widgets["ism_p"] = pin
        editor._widgets["ism_m"] = mode

        def sync_ism() -> None:
            d["pin"] = pin.currentText()
            d["mode"] = mode.currentText()

        sync_wrap(sync_ism)
        return True

    if t == "io_set_out":
        _horizontal_margins(editor)
        pin = QComboBox()
        pin.setObjectName("BlockCombo")
        pin.addItems(["1A", "1B", "2A", "2B"])
        pin.setCurrentText(str(d.get("pin", "1A")))
        st = QComboBox()
        st.setObjectName("BlockCombo")
        st.addItems(["HIGH", "LOW"])
        st.setCurrentText(str(d.get("state", "HIGH")))
        pin.currentTextChanged.connect(editor._emit_changed)
        st.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Set Pin"), 0, 0)
        g.addWidget(pin, 0, 1)
        g.addWidget(editor._label("to state"), 0, 2)
        g.addWidget(st, 0, 3)
        editor._widgets["iso_p"] = pin
        editor._widgets["iso_s"] = st

        def sync_iso() -> None:
            d["pin"] = pin.currentText()
            d["state"] = st.currentText()

        sync_wrap(sync_iso)
        return True

    if t == "io_get_in":
        _horizontal_margins(editor)
        pin = QComboBox()
        pin.setObjectName("BlockCombo")
        pin.addItems(["1A", "1B", "2A", "2B"])
        pin.setCurrentText(str(d.get("pin", "1A")))
        pin.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Get Pin"), 0, 0)
        g.addWidget(pin, 0, 1)
        g.addWidget(editor._label("state"), 0, 2)
        editor._widgets["igi_p"] = pin

        def sync_igi() -> None:
            d["pin"] = pin.currentText()

        sync_wrap(sync_igi)
        return True

    if t == "io_state":
        _horizontal_margins(editor)
        st = QComboBox()
        st.setObjectName("BlockCombo")
        st.addItems(["HIGH", "LOW"])
        st.setCurrentText(str(d.get("level", "HIGH")))
        st.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("state"), 0, 0)
        g.addWidget(st, 0, 1)
        editor._widgets["ios_s"] = st

        def sync_ios() -> None:
            d["level"] = st.currentText()

        sync_wrap(sync_ios)
        return True

    if t == "io_switch":
        _horizontal_margins(editor)
        sw = QComboBox()
        sw.setObjectName("BlockCombo")
        sw.addItems(["SW1", "SW2"])
        sw.setCurrentText(str(d.get("sw", "SW1")))
        st = QComboBox()
        st.setObjectName("BlockCombo")
        st.addItems(["HIGH", "LOW"])
        st.setCurrentText(str(d.get("state", "HIGH")))
        sw.currentTextChanged.connect(editor._emit_changed)
        st.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Set 12V Switch"), 0, 0)
        g.addWidget(sw, 0, 1)
        g.addWidget(editor._label("to state"), 0, 2)
        g.addWidget(st, 0, 3)
        editor._widgets["isw_w"] = sw
        editor._widgets["isw_s"] = st

        def sync_isw() -> None:
            d["sw"] = sw.currentText()
            d["state"] = st.currentText()

        sync_wrap(sync_isw)
        return True

    if t == "ioext_get_a":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["AO1", "AO2", "AI1", "AI2"])
        cb.setCurrentText(str(d.get("pin", "AO1")))
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Get"), 0, 0)
        g.addWidget(cb, 0, 1)
        editor._widgets["ioa_p"] = cb

        def sync_ioa() -> None:
            d["pin"] = cb.currentText()

        sync_wrap(sync_ioa)
        return True

    if t == "ioext_get_d":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["DO1", "DO2", "DI1", "DI2"])
        cb.setCurrentText(str(d.get("pin", "DO1")))
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Get"), 0, 0)
        g.addWidget(cb, 0, 1)
        editor._widgets["iod_p"] = cb

        def sync_iod() -> None:
            d["pin"] = cb.currentText()

        sync_wrap(sync_iod)
        return True

    # ——— Tool / TCP ———
    if t == "tool_scan":
        _horizontal_margins(editor)
        lab = QLabel("Scan & Update tool")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_ts() -> None:
            pass

        sync_wrap(sync_ts)
        return True

    if t == "tool_gripper_speed":
        _horizontal_margins(editor)
        act = QComboBox()
        act.setObjectName("BlockCombo")
        act.addItems(["open", "close"])
        act.setCurrentText(str(d.get("action", "open")))
        sp = QSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(1, 1000)
        sp.setValue(int(d.get("speed", 500)))
        act.currentTextChanged.connect(editor._emit_changed)
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(act, 0, 0)
        g.addWidget(editor._label("Gripper speed"), 0, 1)
        g.addWidget(sp, 0, 2)
        editor._widgets["tgs_a"] = act
        editor._widgets["tgs_s"] = sp

        def sync_tgs() -> None:
            d["action"] = act.currentText()
            d["speed"] = int(sp.value())

        sync_wrap(sync_tgs)
        return True

    if t == "tool_vacuum":
        _horizontal_margins(editor)
        act = QComboBox()
        act.setObjectName("BlockCombo")
        act.addItems(["pull", "push"])
        act.setCurrentText(str(d.get("action", "pull")))
        act.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(act, 0, 0)
        g.addWidget(editor._label("air (vacuum)"), 0, 1)
        editor._widgets["tv_a"] = act

        def sync_tv() -> None:
            d["action"] = act.currentText()

        sync_wrap(sync_tv)
        return True

    if t == "tool_electro_pin":
        _horizontal_margins(editor)
        cb = QComboBox()
        cb.setObjectName("BlockCombo")
        cb.addItems(["1A", "1B", "2A", "2B"])
        cb.setCurrentText(str(d.get("pin", "1A")))
        cb.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Electromagnet pin"), 0, 0)
        g.addWidget(cb, 0, 1)
        editor._widgets["tep_p"] = cb

        def sync_tep() -> None:
            d["pin"] = cb.currentText()

        sync_wrap(sync_tep)
        return True

    if t == "tcp_toggle":
        _horizontal_margins(editor)
        md = QComboBox()
        md.setObjectName("BlockCombo")
        md.addItems(["Activate", "Deactivate"])
        md.setCurrentText(str(d.get("mode", "Activate")))
        md.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(md, 0, 0)
        g.addWidget(editor._label("TCP"), 0, 1)
        editor._widgets["tcp_m"] = md

        def sync_tcp() -> None:
            d["mode"] = md.currentText()

        sync_wrap(sync_tcp)
        return True

    if t == "tcp_set":
        _vertical_margins(editor)
        g.addWidget(editor._label("Set TCP to pose"), 0, 0, 1, 6)
        pose = d.get("pose")
        if not isinstance(pose, list) or len(pose) < 6:
            pose = [0.0] * 6
        labels = ["x", "y", "z", "roll", "pitch", "yaw"]
        for i, lb in enumerate(labels):
            sp = QDoubleSpinBox()
            sp.setObjectName("BlockSpin")
            sp.setRange(-10.0, 10.0)
            sp.setDecimals(4)
            sp.setValue(float(pose[i]))
            sp.valueChanged.connect(editor._emit_changed)
            row = 1 + i // 3
            col = (i % 3) * 2
            g.addWidget(editor._label(lb), row, col)
            g.addWidget(sp, row, col + 1)
            editor._widgets[f"tcp_p{i}"] = sp

        def sync_tcp2() -> None:
            d["pose"] = [float(editor._widgets[f"tcp_p{i}"].value()) for i in range(6)]

        sync_wrap(sync_tcp2)
        return True

    # ——— Sound / LED ———
    if t == "snd_volume":
        _horizontal_margins(editor)
        sp = QSpinBox()
        sp.setObjectName("BlockSpin")
        sp.setRange(0, 100)
        sp.setValue(int(d.get("percent", 100)))
        sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("volume %"), 0, 0)
        g.addWidget(sp, 0, 1)
        editor._widgets["snd_v"] = sp

        def sync_sndv() -> None:
            d["percent"] = int(sp.value())

        sync_wrap(sync_sndv)
        return True

    if t == "snd_play":
        _horizontal_margins(editor)
        sn = QLineEdit()
        sn.setObjectName("BlockLineEdit")
        sn.setText(str(d.get("sound", "")))
        sn.textChanged.connect(editor._emit_changed)
        bl = QComboBox()
        bl.setObjectName("BlockCombo")
        bl.addItems(["true", "false"])
        bl.setCurrentText(str(d.get("blocking", "false")))
        bl.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Play"), 0, 0)
        g.addWidget(sn, 0, 1)
        g.addWidget(editor._label("blocking"), 0, 2)
        g.addWidget(bl, 0, 3)
        editor._widgets["snd_s"] = sn
        editor._widgets["snd_b"] = bl

        def sync_sndp() -> None:
            d["sound"] = sn.text()
            d["blocking"] = bl.currentText()

        sync_wrap(sync_sndp)
        return True

    if t == "snd_partial":
        _horizontal_margins(editor)
        sn = QLineEdit()
        sn.setObjectName("BlockLineEdit")
        sn.setText(str(d.get("sound", "")))
        sn.textChanged.connect(editor._emit_changed)
        t0 = QDoubleSpinBox()
        t1 = QDoubleSpinBox()
        for sp in (t0, t1):
            sp.setObjectName("BlockSpin")
            sp.setRange(0.0, 1e6)
            sp.setDecimals(3)
        t0.setValue(float(d.get("t0", 0.0)))
        t1.setValue(float(d.get("t1", 1.0)))
        t0.valueChanged.connect(editor._emit_changed)
        t1.valueChanged.connect(editor._emit_changed)
        bl = QComboBox()
        bl.setObjectName("BlockCombo")
        bl.addItems(["true", "false"])
        bl.setCurrentText(str(d.get("blocking", "false")))
        bl.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(sn, 0, 0, 1, 4)
        g.addWidget(editor._label("from"), 1, 0)
        g.addWidget(t0, 1, 1)
        g.addWidget(editor._label("to"), 1, 2)
        g.addWidget(t1, 1, 3)
        g.addWidget(editor._label("blocking"), 2, 0)
        g.addWidget(bl, 2, 1)
        editor._widgets["sndp_s"] = sn
        editor._widgets["sndp_t0"] = t0
        editor._widgets["sndp_t1"] = t1
        editor._widgets["sndp_b"] = bl

        def sync_sndpa() -> None:
            d["sound"] = sn.text()
            d["t0"] = float(t0.value())
            d["t1"] = float(t1.value())
            d["blocking"] = bl.currentText()

        sync_wrap(sync_sndpa)
        return True

    if t == "snd_stop":
        _horizontal_margins(editor)
        lab = QLabel("Stop sound")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_snds() -> None:
            pass

        sync_wrap(sync_snds)
        return True

    if t == "led_rgb":
        _horizontal_margins(editor)
        r = QSpinBox()
        g0 = QSpinBox()
        b = QSpinBox()
        for sp, val, key in ((r, 15, "r"), (g0, 50, "g"), (b, 255, "b")):
            sp.setObjectName("BlockSpin")
            sp.setRange(0, 255)
            sp.setValue(int(d.get(key, val)))
            sp.valueChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("R"), 0, 0)
        g.addWidget(r, 0, 1)
        g.addWidget(editor._label("G"), 0, 2)
        g.addWidget(g0, 0, 3)
        g.addWidget(editor._label("B"), 0, 4)
        g.addWidget(b, 0, 5)
        editor._widgets["led_r"] = r
        editor._widgets["led_g"] = g0
        editor._widgets["led_b"] = b

        def sync_led() -> None:
            d["r"] = int(r.value())
            d["g"] = int(g0.value())
            d["b"] = int(b.value())

        sync_wrap(sync_led)
        return True

    if t == "led_none":
        _horizontal_margins(editor)
        lab = QLabel("Led ring — None")
        lab.setObjectName("BlockTitle")
        g.addWidget(lab, 0, 0, 1, 2)

        def sync_ledn() -> None:
            pass

        sync_wrap(sync_ledn)
        return True

    if t == "led_solid":
        _horizontal_margins(editor)
        r = QSpinBox()
        g0 = QSpinBox()
        b = QSpinBox()
        for sp, val, key in ((r, 15, "r"), (g0, 50, "g"), (b, 255, "b")):
            sp.setObjectName("BlockSpin")
            sp.setRange(0, 255)
            sp.setValue(int(d.get(key, val)))
            sp.valueChanged.connect(editor._emit_changed)
        w = QComboBox()
        w.setObjectName("BlockCombo")
        w.addItems(["true", "false"])
        w.setCurrentText(str(d.get("wait", "false")))
        w.currentTextChanged.connect(editor._emit_changed)
        g.addWidget(editor._label("Solid RGB"), 0, 0)
        g.addWidget(r, 0, 1)
        g.addWidget(g0, 0, 2)
        g.addWidget(b, 0, 3)
        g.addWidget(editor._label("wait"), 0, 4)
        g.addWidget(w, 0, 5)
        editor._widgets["lds_r"] = r
        editor._widgets["lds_g"] = g0
        editor._widgets["lds_b"] = b
        editor._widgets["lds_w"] = w

        def sync_lds() -> None:
            d["r"] = int(r.value())
            d["g"] = int(g0.value())
            d["b"] = int(b.value())
            d["wait"] = w.currentText()

        sync_wrap(sync_lds)
        return True

    return False
