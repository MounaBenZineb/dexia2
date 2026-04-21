"""Program execution from JSON block lists."""

from __future__ import annotations

import json
import time
import math
import random
from enum import Enum
from typing import Any, Callable, Optional


class ProgramStepType(str, Enum):
    MOVE = "move"
    POSE = "pose"
    GRIPPER = "gripper"
    WAIT = "wait"
    LOOP = "loop"


def normalize_program(raw: dict[str, Any]) -> list[dict[str, Any]]:
    blocks = raw.get("program")
    if not isinstance(blocks, list):
        raise ValueError("JSON must contain a 'program' array")
    return [dict(b) for b in blocks]


def evaluate_expression(expr: Any, context: dict[str, Any]) -> Any:
    """Évalue récursivement un bloc (logique, maths, variables)."""
    if expr is None:
        return None
    if not isinstance(expr, dict):
        if isinstance(expr, str):
            if expr.lower() == "true": return True
            if expr.lower() == "false": return False
            try: return float(expr)
            except: return expr
        return expr

    stype = expr.get("type", "")

    # --- MATH ---
    if stype == "math_number":
        return float(expr.get("value", 0.0))
    if stype == "math_arith":
        left = evaluate_expression(expr.get("left"), context)
        right = evaluate_expression(expr.get("right"), context)
        op = expr.get("op", "+")
        try:
            if op == "+": return float(left) + float(right)
            if op in ("-", "−"): return float(left) - float(right)
            if op in ("*", "×"): return float(left) * float(right)
            if op in ("/", "÷"): return float(left) / float(right) if float(right) != 0 else 0.0
            if op == "^": return float(left) ** float(right)
        except: return 0.0
    if stype == "math_random_int":
        a = evaluate_expression(expr.get("a", 0), context)
        b = evaluate_expression(expr.get("b", 100), context)
        return random.randint(int(min(a,b)), int(max(a,b)))

    # --- LOGIQUE ---
    if stype == "logic_compare_math":
        left = evaluate_expression(expr.get("left"), context)
        right = evaluate_expression(expr.get("right"), context)
        op = expr.get("op", "=")
        try:
            l, r = float(left), float(right)
            if op == "=": return l == r
            if op in ("!=", "≠"): return l != r
            if op == "<": return l < r
            if op in ("<=", "≤"): return l <= r
            if op == ">": return l > r
            if op in (">=", "≥"): return l >= r
        except:
            return left == right
    if stype == "logic_compare_bool":
        left = evaluate_expression(expr.get("left"), context)
        right = evaluate_expression(expr.get("right"), context)
        op = expr.get("op", "and").lower()
        if op == "and": return bool(left) and bool(right)
        if op == "or": return bool(left) or bool(right)
    if stype == "logic_not":
        val = evaluate_expression(expr.get("value"), context)
        return not bool(val)
    if stype == "logic_bool_const":
        val = str(expr.get("value", "true")).lower()
        return val == "true"
    if stype == "logic_null":
        return None

    # --- VARIABLES ---
    if stype == "var_get":
        name = str(expr.get("name", "var"))
        return context.get(name, 0.0)

    # Par défaut, retourner la valeur brute ou 0
    return expr.get("value", 0.0)


def execute_program(
    program: list[dict[str, Any]],
    on_move_joints: Callable[[list[float]], bool],
    on_move_pose: Callable[[list[float]], bool],
    on_gripper: Callable[[str], bool],
    should_stop: Callable[[], bool],
    on_step: Optional[Callable[[int, dict[str, Any]], None]] = None,
    context: Optional[dict[str, Any]] = None
) -> None:
    """Execute a program list; supports AST logic, variables, and loops."""
    if context is None:
        context = {}

    i = 0
    while i < len(program):
        if should_stop():
            return
        step = program[i]
        if on_step:
            on_step(i, step)
        stype = step.get("type")
        
        if stype == ProgramStepType.MOVE.value or stype == "move_joints":
            joints = step.get("joints")
            if not isinstance(joints, list) or len(joints) < 6:
                raise ValueError(f"Invalid joints at step {i}")
            import math
            on_move_joints([math.radians(float(x)) for x in joints[:6]])
        elif stype == ProgramStepType.POSE.value or stype == "move_pose":
            pose = step.get("pose")
            if not isinstance(pose, list) or len(pose) != 6:
                raise ValueError(f"Invalid pose at step {i}")
            on_move_pose([float(x) for x in pose])
        elif stype == ProgramStepType.GRIPPER.value:
            state = str(step.get("state", "open"))
            on_gripper(state)
        elif stype == ProgramStepType.WAIT.value:
            # Peut-être dynamique grâce à 'duration_expr' ?
            dur_expr = step.get("duration", 0.0)
            duration = float(evaluate_expression(dur_expr, context))
            t0 = time.time()
            while time.time() - t0 < duration:
                if should_stop():
                    return
                time.sleep(0.02)
        elif stype == ProgramStepType.LOOP.value:
            count = int(evaluate_expression(step.get("count", 1), context))
            inner = step.get("steps")
            if not isinstance(inner, list):
                raise ValueError(f"Loop at step {i} needs 'steps' array")
            for _ in range(max(0, count)):
                if should_stop():
                    return
                execute_program(
                    [dict(s) for s in inner],
                    on_move_joints,
                    on_move_pose,
                    on_gripper,
                    should_stop,
                    on_step,
                    context
                )
        
        # --- CONDITIONS DE CONTROLE ---
        elif stype == "logic_if":
            try:
                condition_ok = bool(evaluate_expression(step.get("condition"), context))
            except:
                condition_ok = str(step.get("condition")).lower() == "true"
            
            if condition_ok:
                inner = step.get("steps")
                if isinstance(inner, list) and inner:
                    execute_program([dict(s) for s in inner], on_move_joints, on_move_pose, on_gripper, should_stop, on_step, context)
            else:
                else_inner = step.get("else_steps")
                if isinstance(else_inner, list) and else_inner:
                    execute_program([dict(s) for s in else_inner], on_move_joints, on_move_pose, on_gripper, should_stop, on_step, context)
                    
        elif stype == "loop_while":
            while True:
                if should_stop(): return
                try:
                    cond = bool(evaluate_expression(step.get("condition"), context))
                except:
                    cond = str(step.get("condition")).lower() == "true"
                if not cond: break
                
                inner = step.get("steps")
                if isinstance(inner, list) and inner:
                    execute_program([dict(s) for s in inner], on_move_joints, on_move_pose, on_gripper, should_stop, on_step, context)
                    
        # --- VARIABLES ---
        elif stype == "var_set":
            name = str(step.get("name", "var"))
            val = evaluate_expression(step.get("value_expr", 0), context)
            context[name] = val
        elif stype == "var_change":
            name = str(step.get("name", "var"))
            delta = float(evaluate_expression(step.get("delta", 1), context))
            current = context.get(name, 0.0)
            context[name] = float(current) + delta

        # --- EXTRAS DE BASE ---
        elif stype == "comment":
            pass
        elif stype == "conveyor":
            # Robot I/O (ex. convoyeur)
            time.sleep(0.05)
        elif stype == "logic_try":
            inner = step.get("steps")
            if isinstance(inner, list) and inner:
                try:
                    execute_program([dict(s) for s in inner], on_move_joints, on_move_pose, on_gripper, should_stop, on_step, context)
                except Exception as e:
                    print(f"Bloc try échoué: {e}")
        elif isinstance(stype, str) and (
            stype.startswith("math_")
            or stype.startswith("list_")
            or stype.startswith("var_")
            or stype.startswith("logic_")
            or stype.startswith("func_")
            or stype.startswith("util_")
            or stype.startswith("arm_")
            or stype.startswith("mov_")
            or stype.startswith("io")
            or stype.startswith("tool_")
            or stype.startswith("tcp_")
            or stype.startswith("snd_")
            or stype.startswith("led_")
        ):
            # Si c'est une expression évaluée seule (ex bloc log inactif), on l'évalue dans le vide
            evaluate_expression(step, context)

        i += 1


def load_program_json(path: str) -> list[dict[str, Any]]:
    with open(path, encoding="utf-8") as f:
        data: Any = json.load(f)
    return normalize_program(data)


def save_program_json(path: str, program: list[dict[str, Any]]) -> None:
    payload = {"program": program}
    with open(path, "w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2)
