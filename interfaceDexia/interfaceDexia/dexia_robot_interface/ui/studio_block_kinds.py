"""
Définitions des blocs alignés sur le manuel Niryo Studio (couleurs, libellés, défauts).
Branding interface : DeXia.
"""

from __future__ import annotations

import copy
from typing import Any

# Couleurs de remplissage (classe de style → hex)
STUDIO_FILL: dict[str, str] = {
    "loops": "#43A047",
    "math": "#5C6BC0",
    "lists": "#7E57C2",
    "variables": "#FB8C00",
    "functions": "#7E57C2",
    "utility": "#A1887F",
    "arm": "#66BB6A",
    "movement": "#1E88E5",
    "io": "#D04444",
    "ioext": "#E57373",
    "tool": "#CF8B2E",
    "sound": "#FFAB91",
    "light": "#F48FB1",
    "logic": "#5C81A6",
    "motion": "#EC407A",
    "control": "#FB8C00",
    "loop": "#43A047",
    "tool_legacy": "#A1887F",
    "comment": "#B0BEC5",
    "conveyor": "#00897B",
    "default": "#5C6BC0",
}


def style_class_for_type(typename: str) -> str:
    t = str(typename)
    if t.startswith("logic_"):
        return "logic"
    if t == "loop" or t.startswith("loop_"):
        return "loops"
    if t.startswith("math_"):
        return "math"
    if t.startswith("list_"):
        return "lists"
    if t.startswith("var_"):
        return "variables"
    if t.startswith("func_"):
        return "functions"
    if t.startswith("util_"):
        return "utility"
    if t.startswith("arm_"):
        return "arm"
    if t in ("move", "pose", "move_pose", "move_joints") or t.startswith("mov_"):
        return "movement"
    if t.startswith("io_") and not t.startswith("ioext_"):
        return "io"
    if t.startswith("ioext_"):
        return "ioext"
    if t.startswith("tool_") or t == "gripper":
        return "tool"
    if t.startswith("snd_"):
        return "sound"
    if t.startswith("led_"):
        return "light"
    if t in ("wait", "comment"):
        return "comment" if t == "comment" else "utility"
    if t == "conveyor":
        return "conveyor"
    return "default"


# Types dessinés en bandeau horizontal (reporter / commande horizontale)
HORIZONTAL_TYPES: frozenset[str] = frozenset(
    {
        "logic_compare_math",
        "logic_compare_bool",
        "logic_not",
        "logic_bool_const",
        "logic_null",
        "loop_break",
        "math_number",
        "math_arith",
        "math_check",
        "math_round",
        "math_list_op",
        "math_mod",
        "math_constrain",
        "math_random_int",
        "list_create_empty",
        "list_length",
        "list_is_empty",
        "list_get",
        "list_sort",
        "var_get",
        "func_return",
        "func_call",
        "util_breakpoint",
        "arm_learning",
        "arm_speed",
        "mov_joints_value",
        "mov_saved_pose",
        "mov_shift",
        "mov_pick",
        "mov_place",
        "io_get_pin",
        "io_set_mode",
        "io_set_out",
        "io_get_in",
        "io_state",
        "io_switch",
        "ioext_get_a",
        "ioext_get_d",
        "tool_scan",
        "tool_gripper_speed",
        "tool_vacuum",
        "tool_electro_pin",
        "tcp_toggle",
        "tcp_set",
        "snd_volume",
        "snd_play",
        "snd_partial",
        "snd_stop",
        "led_rgb",
        "led_none",
        "led_solid",
    }
)


BLOCK_LABELS: dict[str, str] = {
    # Loops
    "loop": "repeat … times",
    "loop_while": "repeat while / until",
    "loop_for": "count with … from … to …",
    "loop_for_each": "for each item in list",
    "loop_break": "break out of loop",
    # Math
    "math_number": "set number",
    "math_arith": "+ − × ÷ ^",
    "math_check": "is even / odd / …",
    "math_round": "round",
    "math_list_op": "sum / min / max … of list",
    "math_mod": "remainder",
    "math_constrain": "constrain",
    "math_random_int": "random integer",
    # Lists
    "list_create_empty": "create empty list",
    "list_create_with": "create list with",
    "list_repeat_item": "create list with item repeated",
    "list_length": "length of list",
    "list_is_empty": "is empty",
    "list_index_of": "find index of item",
    "list_get": "get / remove item",
    "list_set": "set item at index",
    "list_sub": "copy list portion",
    "list_sort": "sort list",
    # Variables
    "var_set": "set variable to",
    "var_change": "change variable by",
    "var_get": "get variable",
    # Functions
    "func_create": "to function …",
    "func_create_return": "to function … with return",
    "func_return": "return",
    "func_call": "call function",
    # Utility
    "util_breakpoint": "Break Point",
    # Arm
    "arm_learning": "learning mode",
    "arm_speed": "Set arm max speed",
    # Movement (extra)
    "mov_joints_value": "Joints (values)",
    "mov_saved_pose": "Saved pose",
    "mov_shift": "Shift pose",
    "mov_pick": "Pick from pose",
    "mov_place": "Place from pose",
    "mov_trajectory": "Move trajectory",
    # I/O
    "io_get_pin": "Get I/O pin",
    "io_set_mode": "Set pin mode",
    "io_set_out": "Set output state",
    "io_get_in": "Get input state",
    "io_state": "state HIGH/LOW",
    "io_switch": "Set 12V Switch",
    "ioext_get_a": "Get Analog I/O",
    "ioext_get_d": "Get Digital I/O",
    # Tool (extended labels manuel)
    "tool_scan": "Scan & Update tool",
    "tool_gripper_speed": "Open/Close gripper speed",
    "tool_vacuum": "Pull / Push air",
    "tool_electro_pin": "Electromagnet pin",
    # TCP
    "tcp_toggle": "Activate / Deactivate TCP",
    "tcp_set": "Set TCP",
    # Sound / Light
    "snd_volume": "Set sound volume",
    "snd_play": "Play sound",
    "snd_partial": "Play partial sound",
    "snd_stop": "Stop sound",
    "led_rgb": "Set color RGB",
    "led_none": "Led ring — None",
    "led_solid": "Led ring — Solid",
}


BLOCKS_BY_CATEGORY: dict[str, list[str]] = {
    "loops": ["loop", "loop_while", "loop_for", "loop_for_each", "loop_break"],
    "math": [
        "math_number",
        "math_arith",
        "math_check",
        "math_round",
        "math_list_op",
        "math_mod",
        "math_constrain",
        "math_random_int",
    ],
    "lists": [
        "list_create_empty",
        "list_create_with",
        "list_repeat_item",
        "list_length",
        "list_is_empty",
        "list_index_of",
        "list_get",
        "list_set",
        "list_sub",
        "list_sort",
    ],
    "variables": ["var_set", "var_change", "var_get"],
    "functions": ["func_create", "func_create_return", "func_return", "func_call"],
    "utility": ["wait", "comment", "util_breakpoint"],
    "arm": ["arm_learning", "arm_speed"],
    "movement": [
        "move_joints",
        "move_pose",
        "mov_joints_value",
        "mov_saved_pose",
        "mov_shift",
        "mov_pick",
        "mov_place",
        "mov_trajectory",
    ],
    "io": [
        "io_get_pin",
        "io_set_mode",
        "io_set_out",
        "io_get_in",
        "io_state",
        "io_switch",
    ],
    "io_ned2": ["ioext_get_a", "ioext_get_d"],
    "tool": [
        "gripper_open",
        "gripper_close",
        "tool_scan",
        "tool_gripper_speed",
        "tool_vacuum",
        "tool_electro_pin",
        "tcp_toggle",
        "tcp_set",
    ],
    "frames": [],
    "vision": [],
    "conveyor": ["conveyor_control"],
    "light_sound": ["snd_volume", "snd_play", "snd_partial", "snd_stop", "led_rgb", "led_none", "led_solid"],
}


_DEFAULTS: dict[str, dict[str, Any]] = {
    "loop_while": {"type": "loop_while", "mode": "while", "condition": "true", "steps": []},
    "loop_for": {
        "type": "loop_for",
        "var": "i",
        "from": 0,
        "to": 10,
        "by": 1,
        "steps": [],
    },
    "loop_for_each": {"type": "loop_for_each", "var": "item", "list_expr": "", "steps": []},
    "loop_break": {"type": "loop_break", "target": "loop"},
    "math_number": {"type": "math_number", "value": 0.0},
    "math_arith": {"type": "math_arith", "op": "+", "left": 0.0, "right": 0.0},
    "math_check": {"type": "math_check", "check": "even", "value": 0.0},
    "math_round": {"type": "math_round", "mode": "round", "value": 0.0},
    "math_list_op": {"type": "math_list_op", "op": "sum", "list_id": ""},
    "math_mod": {"type": "math_mod", "a": 0.0, "b": 1.0},
    "math_constrain": {"type": "math_constrain", "value": 0.0, "low": 0.0, "high": 1.0},
    "math_random_int": {"type": "math_random_int", "a": 0, "b": 100},
    "list_create_empty": {"type": "list_create_empty"},
    "list_create_with": {"type": "list_create_with", "count": 3},
    "list_repeat_item": {"type": "list_repeat_item", "item": "0", "times": 5},
    "list_length": {"type": "list_length", "list_id": ""},
    "list_is_empty": {"type": "list_is_empty", "list_id": ""},
    "list_index_of": {"type": "list_index_of", "list_id": "", "which": "first", "item": ""},
    "list_get": {"type": "list_get", "list_id": "", "action": "get", "index": 1},
    "list_set": {"type": "list_set", "list_id": "", "index": 1, "value": ""},
    "list_sub": {"type": "list_sub", "list_id": "", "from_i": 1, "to_i": 2},
    "list_sort": {
        "type": "list_sort",
        "kind": "numeric",
        "order": "ascending",
        "list_id": "",
    },
    "var_set": {"type": "var_set", "name": "var", "value_expr": "0"},
    "var_change": {"type": "var_change", "name": "var", "delta": 1.0},
    "var_get": {"type": "var_get", "name": "var"},
    "func_create": {"type": "func_create", "name": "my_func", "steps": []},
    "func_create_return": {"type": "func_create_return", "name": "my_func", "steps": []},
    "func_return": {"type": "func_return", "condition": "true", "value": "0"},
    "func_call": {"type": "func_call", "name": "my_func"},
    "util_breakpoint": {"type": "util_breakpoint"},
    "arm_learning": {"type": "arm_learning", "activate": "Activate"},
    "arm_speed": {"type": "arm_speed", "percent": 100},
    "mov_joints_value": {"type": "mov_joints_value", "joints": [0.0] * 6},
    "mov_saved_pose": {"type": "mov_saved_pose", "pose_id": "home"},
    "mov_shift": {
        "type": "mov_shift",
        "mode": "Standard",
        "axis": "AXIS_X",
        "delta": 0.0,
    },
    "mov_pick": {"type": "mov_pick"},
    "mov_place": {"type": "mov_place"},
    "mov_trajectory": {"type": "mov_trajectory", "smooth_m": 0.05, "waypoints": []},
    "io_get_pin": {"type": "io_get_pin", "pin": "1A"},
    "io_set_mode": {"type": "io_set_mode", "pin": "1A", "mode": "INPUT"},
    "io_set_out": {"type": "io_set_out", "pin": "1A", "state": "HIGH"},
    "io_get_in": {"type": "io_get_in", "pin": "1A"},
    "io_state": {"type": "io_state", "level": "HIGH"},
    "io_switch": {"type": "io_switch", "sw": "SW1", "state": "HIGH"},
    "ioext_get_a": {"type": "ioext_get_a", "pin": "AO1"},
    "ioext_get_d": {"type": "ioext_get_d", "pin": "DO1"},
    "tool_scan": {"type": "tool_scan"},
    "tool_gripper_speed": {"type": "tool_gripper_speed", "action": "open", "speed": 500},
    "tool_vacuum": {"type": "tool_vacuum", "action": "pull"},
    "tool_electro_pin": {"type": "tool_electro_pin", "pin": "1A"},
    "tcp_toggle": {"type": "tcp_toggle", "mode": "Activate"},
    "tcp_set": {"type": "tcp_set", "pose": [0.0] * 6},
    "snd_volume": {"type": "snd_volume", "percent": 100},
    "snd_play": {"type": "snd_play", "sound": "", "blocking": "false"},
    "snd_partial": {"type": "snd_partial", "sound": "", "t0": 0.0, "t1": 1.0, "blocking": "false"},
    "snd_stop": {"type": "snd_stop"},
    "led_rgb": {"type": "led_rgb", "r": 15, "g": 50, "b": 255},
    "led_none": {"type": "led_none"},
    "led_solid": {"type": "led_solid", "r": 15, "g": 50, "b": 255, "wait": "false"},
}


def default_payload(kind: str) -> dict[str, Any] | None:
    """Copie profonde du payload par kind (clé palette)."""
    if kind not in _DEFAULTS:
        return None
    return copy.deepcopy(_DEFAULTS[kind])


def _build_type_to_label() -> dict[str, str]:
    m: dict[str, str] = {}
    for kind, payload in _DEFAULTS.items():
        t = str(payload.get("type", ""))
        if t:
            m[t] = BLOCK_LABELS.get(kind, kind)
    return m


TYPE_TO_LABEL: dict[str, str] = _build_type_to_label()


def title_for_data(data: dict[str, Any]) -> str:
    t = str(data.get("type", ""))
    return TYPE_TO_LABEL.get(t, t)


def is_horizontal_type(typename: str) -> bool:
    return str(typename) in HORIZONTAL_TYPES
