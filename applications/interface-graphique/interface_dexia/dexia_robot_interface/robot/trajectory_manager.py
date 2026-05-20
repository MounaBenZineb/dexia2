"""Program execution from JSON block lists."""

from __future__ import annotations

import json
import os
import time
import math
import random
from enum import Enum
from typing import Any, Callable, Optional

from dexia_robot_interface.robot.sim_scene_limits import clamp_simulation_object_for_gripper


class ProgramStepType(str, Enum):
    MOVE = "move"
    POSE = "pose"
    GRIPPER = "gripper"
    WAIT = "wait"
    LOOP = "loop"


def normalize_program(raw: Any) -> list[dict[str, Any]]:
    if isinstance(raw, list):
        return [dict(b) for b in raw if isinstance(b, dict)]
    if isinstance(raw, dict):
        blocks = raw.get("program")
        if isinstance(blocks, list):
            return [dict(b) for b in blocks if isinstance(b, dict)]
    raise ValueError("JSON doit être une liste de blocs ou un objet {\"program\": [...]}")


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


def _sim_object_presets() -> dict[str, dict[str, Any]]:
    """Primitives éducatives dans le repère de la vue 3D (m, y vers le haut)."""
    return {
        "cylinder_blue": {
            "kind": "cylinder",
            "rgb": [0.18, 0.42, 0.92],
            "center": [0.40, 0.11, 0.12],
            "radius": 0.0096,
            "height": 0.055,
        },
        "cube_red": {
            "kind": "box",
            "rgb": [0.92, 0.22, 0.22],
            "center": [0.30, 0.082, 0.20],
            "half": 0.0097,
        },
        "sphere_green": {
            "kind": "sphere",
            "rgb": [0.22, 0.82, 0.38],
            "center": [0.36, 0.095, 0.06],
            "radius": 0.0097,
        },
    }


def _pick_center_overrides() -> dict[tuple[str, str], tuple[float, float, float]]:
    """Centres pick (m) mesurés sur la table réelle : JSON fichier ou inline."""

    out: dict[tuple[str, str], tuple[float, float, float]] = {}

    def _merge(data: Any) -> None:
        if not isinstance(data, dict):
            return
        for k, v in data.items():
            if not isinstance(k, str) or "|" not in k:
                continue
            a, b = k.split("|", 1)
            if isinstance(v, (list, tuple)) and len(v) >= 3:
                out[(a.strip().lower(), b.strip().lower())] = (
                    float(v[0]),
                    float(v[1]),
                    float(v[2]),
                )

    path = os.environ.get("DEXIA_PICK_CENTERS_JSON_PATH", "").strip()
    if path:
        try:
            with open(path, encoding="utf-8") as fp:
                _merge(json.loads(fp.read()))
        except OSError:
            pass
        except json.JSONDecodeError:
            pass
    inline = os.environ.get("DEXIA_PICK_CENTERS_JSON", "").strip()
    if inline:
        try:
            _merge(json.loads(inline))
        except json.JSONDecodeError:
            pass
    return out


def _scenario_safe_pose() -> list[float]:
    """Pose de fin de scénario (m, rad), alignée sur le bloc « position sûre »."""

    return [
        float(os.environ.get("DEXIA_SCENARIO_SAFE_X", "0.15")),
        float(os.environ.get("DEXIA_SCENARIO_SAFE_Y", "0.0")),
        float(os.environ.get("DEXIA_SCENARIO_SAFE_Z", "0.35")),
        float(os.environ.get("DEXIA_SCENARIO_SAFE_ROLL", "0.0")),
        float(os.environ.get("DEXIA_SCENARIO_SAFE_PITCH", str(math.pi * 0.25))),
        float(os.environ.get("DEXIA_SCENARIO_SAFE_YAW", "0.0")),
    ]


def _resolve_pick_xyz(shape: str, color: str) -> tuple[float, float, float]:
    """
    Point de préhension (m) aligné sur les objets simu prédéfinis (forme + couleur).
    Valeurs « any » choisissent la première correspondance partielle, sinon zone standard.
    """
    s = (shape or "any").strip().lower()
    c = (color or "any").strip().lower()
    overrides = _pick_center_overrides()
    if s != "any" and c != "any" and (s, c) in overrides:
        return overrides[(s, c)]
    presets = _sim_object_presets()
    pairs: list[tuple[tuple[str, str], list[float]]] = [
        (("cylinder", "blue"), list(presets["cylinder_blue"]["center"][:3])),
        (("box", "red"), list(presets["cube_red"]["center"][:3])),
        (("sphere", "green"), list(presets["sphere_green"]["center"][:3])),
    ]
    if s != "any" and c != "any":
        for (ss, cc), cen in pairs:
            if s == ss and c == cc:
                return float(cen[0]), float(cen[1]), float(cen[2])
    if s != "any":
        for (ss, _), cen in pairs:
            if s == ss:
                return float(cen[0]), float(cen[1]), float(cen[2])
    if c != "any":
        for (_, cc), cen in pairs:
            if c == cc:
                return float(cen[0]), float(cen[1]), float(cen[2])
    return 0.35, 0.10, 0.14


def _scenario_pick_target_xyz(shape: str, color: str) -> tuple[float, float, float]:
    """
    Cible de grasp réelle (centre objet + offsets calibration table/caméra).
    Les offsets permettent de corriger world->base/outil sans recompiler.
    """
    x, y, z = _resolve_pick_xyz(shape, color)
    x += float(os.environ.get("DEXIA_PICK_TARGET_OFFSET_X", "0.0"))
    y += float(os.environ.get("DEXIA_PICK_TARGET_OFFSET_Y", "0.0"))
    z += float(os.environ.get("DEXIA_PICK_TARGET_OFFSET_Z", "0.0"))
    z = max(float(os.environ.get("DEXIA_PICK_TARGET_MIN_Z", "0.01")), z)
    return x, y, z


def _apply_place_offset(
    cur_xyzrpy: list[float],
    where: str,
    *,
    px: float,
    py: float,
    pz: float,
) -> list[float]:
    """Construit une pose 6D à partir de la pose courante et d’un emplacement relatif."""
    x, y, z = float(cur_xyzrpy[0]), float(cur_xyzrpy[1]), float(cur_xyzrpy[2])
    rr, pp, yy = 0.0, 0.0, 0.0
    if len(cur_xyzrpy) >= 6:
        rr, pp, yy = float(cur_xyzrpy[3]), float(cur_xyzrpy[4]), float(cur_xyzrpy[5])
    w = where.strip().lower()
    if w == "left":
        y += 0.14
    elif w == "right":
        y -= 0.14
    elif w == "front":
        x += 0.12
    elif w == "back":
        x -= 0.12
    elif w == "custom":
        x, y, z = float(px), float(py), float(pz)
    else:
        x += 0.10
    return [x, y, z, rr, pp, yy]


def _closest_equivalent_angle(target: float, reference: float) -> float:
    """Angle équivalent à `target` (±2πk) le plus proche de `reference`."""
    two_pi = 2.0 * math.pi
    out = target
    while out - reference > math.pi:
        out -= two_pi
    while out - reference < -math.pi:
        out += two_pi
    return out


def _pick_place_rpy_for_target(tx: float, ty: float, cur_xyzrpy: list[float]) -> tuple[float, float, float]:
    """
    Orientation d’outil logique pour pick/place:
    - yaw : orienté vers la cible (rotation base),
    - pitch : inclinaison de prise configurable (top-down doux),
    - roll : quasi neutre.
    """
    cur_roll = float(cur_xyzrpy[3]) if len(cur_xyzrpy) >= 4 else 0.0
    cur_yaw = float(cur_xyzrpy[5]) if len(cur_xyzrpy) >= 6 else 0.0
    tgt_yaw = math.atan2(float(ty), float(tx))
    yaw = _closest_equivalent_angle(tgt_yaw, cur_yaw)
    roll = float(os.environ.get("DEXIA_PICKPLACE_ROLL_RAD", str(cur_roll * 0.2)))
    pitch = float(os.environ.get("DEXIA_PICKPLACE_PITCH_RAD", "1.25"))
    return roll, pitch, yaw


def _scenario_pick_waypoints(
    *,
    tx: float,
    ty: float,
    tz: float,
    cur_xyzrpy: list[float],
) -> tuple[list[float], list[float], list[float]]:
    """
    Waypoints robustes de grasp:
    1) align hover (au-dessus)
    2) hover stable (même orientation)
    3) grasp (descente précise)
    """
    rr, pp, yy = _pick_place_rpy_for_target(tx, ty, cur_xyzrpy)
    hover_dz = float(os.environ.get("DEXIA_PICK_HOVER_DZ", "0.11"))
    align_dz = float(os.environ.get("DEXIA_PICK_ALIGN_EXTRA_DZ", "0.04"))
    grasp_dz = float(os.environ.get("DEXIA_PICK_GRASP_DZ", "0.012"))
    pre_z = max(float(cur_xyzrpy[2]) + 0.02, tz + hover_dz)
    align_z = pre_z + max(0.0, align_dz)
    grasp_z = tz + grasp_dz
    return (
        [tx, ty, align_z, rr, pp, yy],
        [tx, ty, pre_z, rr, pp, yy],
        [tx, ty, grasp_z, rr, pp, yy],
    )


def _closest_equivalent_base_angle(target: float, reference: float) -> float:
    """Version normalisée pour J1 dans [-pi, pi], au plus proche de la valeur courante."""
    return _closest_equivalent_angle(target, reference)


def _clip_j1(j: float) -> float:
    return max(-math.pi / 2.0, min(math.pi / 2.0, float(j)))


def _clip_arm_quarter(j: float) -> float:
    """Clamp joint value to the intended real arm span [-90°, +90°]."""
    return max(-math.pi / 2.0, min(math.pi / 2.0, float(j)))


def _scenario_base_target_angle(tx: float, ty: float, j1_cur: float) -> float:
    """
    Base target angle for side reach.
    Uses a configurable X reference so side objects produce large J1 rotations.
    """
    x_ref = float(os.environ.get("DEXIA_SCENARIO_BASE_X_REF", "0.34"))
    gain = float(os.environ.get("DEXIA_SCENARIO_BASE_ANGLE_GAIN", "1.15"))
    raw = math.atan2(float(ty), float(tx) - x_ref) * gain
    raw = _closest_equivalent_base_angle(raw, j1_cur)
    return _clip_j1(raw)


def _pose_to_joint_target(
    *,
    x: float,
    y: float,
    z: float | None = None,
    current_j: list[float],
    phase: str,
) -> list[float]:
    """
    Approximation articulaire déterministe pour pick/place.
    J1 oriente la base vers la cible ; J2/J3 pilotent approche / descente.
    """
    j = [float(current_j[k]) if k < len(current_j) else 0.0 for k in range(6)]
    j1_cur = j[0]
    j1_tgt = _scenario_base_target_angle(float(x), float(y), j1_cur)

    # Geometric shaping for J2/J3 to use full effective range.
    # r is measured from a configurable "shoulder x" reference.
    sx = float(os.environ.get("DEXIA_SCENARIO_SHOULDER_X_REF", "0.20"))
    r = math.sqrt((float(x) - sx) ** 2 + float(y) ** 2)
    r_min = float(os.environ.get("DEXIA_SCENARIO_REACH_R_MIN", "0.07"))
    r_max = float(os.environ.get("DEXIA_SCENARIO_REACH_R_MAX", "0.34"))
    rn = 0.0 if r_max <= r_min else max(0.0, min(1.0, (r - r_min) / (r_max - r_min)))

    j2_near = float(os.environ.get("DEXIA_SCENARIO_J2_NEAR_RAD", "1.30"))
    j2_far = float(os.environ.get("DEXIA_SCENARIO_J2_FAR_RAD", "-1.10"))
    j3_near = float(os.environ.get("DEXIA_SCENARIO_J3_NEAR_RAD", "-1.40"))
    j3_far = float(os.environ.get("DEXIA_SCENARIO_J3_FAR_RAD", "-0.30"))
    j2_geom = j2_near + (j2_far - j2_near) * rn
    j3_geom = j3_near + (j3_far - j3_near) * rn

    # Optional Z correction (table/object height).
    zz = float(z if z is not None else os.environ.get("DEXIA_SCENARIO_Z_DEFAULT", "0.10"))
    z_ref = float(os.environ.get("DEXIA_SCENARIO_Z_REF", "0.10"))
    z_gain = float(os.environ.get("DEXIA_SCENARIO_Z_TO_J2_GAIN", "2.2"))
    z_delta = zz - z_ref
    j2_geom += z_gain * z_delta
    j3_geom -= 0.8 * z_gain * z_delta

    approach_j2 = _clip_arm_quarter(j2_geom + float(os.environ.get("DEXIA_SCENARIO_APPROACH_J2_OFFSET_RAD", "-0.14")))
    approach_j3 = _clip_arm_quarter(j3_geom + float(os.environ.get("DEXIA_SCENARIO_APPROACH_J3_OFFSET_RAD", "0.22")))
    grasp_j2 = _clip_arm_quarter(j2_geom + float(os.environ.get("DEXIA_SCENARIO_GRASP_J2_OFFSET_RAD", "0.08")))
    grasp_j3 = _clip_arm_quarter(j3_geom + float(os.environ.get("DEXIA_SCENARIO_GRASP_J3_OFFSET_RAD", "-0.08")))
    # Wrist defaults: force use of J4/J5/J6 for a stable grasp attitude.
    approach_j4 = float(os.environ.get("DEXIA_SCENARIO_APPROACH_J4_RAD", "-0.18"))
    approach_j5 = float(os.environ.get("DEXIA_SCENARIO_APPROACH_J5_RAD", "0.10"))
    approach_j6 = float(os.environ.get("DEXIA_SCENARIO_APPROACH_J6_RAD", "0.00"))
    grasp_j4 = float(os.environ.get("DEXIA_SCENARIO_GRASP_J4_RAD", "-0.34"))
    grasp_j5 = float(os.environ.get("DEXIA_SCENARIO_GRASP_J5_RAD", "0.18"))
    grasp_j6 = float(os.environ.get("DEXIA_SCENARIO_GRASP_J6_RAD", "0.00"))

    p = phase.strip().lower()
    if p in ("approach", "place_approach"):
        j[0] = j1_tgt
        j[1] = approach_j2
        j[2] = approach_j3
        j[3] = approach_j4
        j[4] = approach_j5
        j[5] = approach_j6
    elif p in ("grasp", "place_drop"):
        j[0] = j1_tgt
        j[1] = grasp_j2
        j[2] = grasp_j3
        j[3] = grasp_j4
        j[4] = grasp_j5
        j[5] = grasp_j6
    elif p in ("lift", "place_lift"):
        j[0] = j1_tgt
        j[1] = approach_j2
        j[2] = approach_j3
        j[3] = approach_j4
        j[4] = approach_j5
        j[5] = approach_j6
    else:
        j[0] = j1_tgt
    return j


def _resolve_place_xy(where: str, cur_xyzrpy: list[float], px: float, py: float, pz: float) -> tuple[float, float]:
    pose = _apply_place_offset(cur_xyzrpy, where, px=px, py=py, pz=pz)
    return float(pose[0]), float(pose[1])


def _scenario_use_moveit_pose_path() -> bool:
    """Scénarios: utiliser prioritairement des poses (MoveIt) si disponible."""
    v = os.environ.get("DEXIA_SCENARIO_USE_MOVEIT_PATH", "1").strip().lower()
    return v in ("1", "true", "yes", "on")


def _move_pose_step(
    on_move_pose: Callable[[list[float]], bool],
    pose: list[float],
    *,
    settle_s: float,
    should_stop: Callable[[], bool],
) -> bool:
    """Exécute un waypoint pose avec stabilisation et arrêt sûr."""
    on_move_pose([float(x) for x in pose])
    time.sleep(max(0.02, float(settle_s)))
    return not should_stop()


def _refine_joint_grasp_alignment(
    *,
    tx: float,
    ty: float,
    tz: float,
    on_move_joints: Callable[[list[float]], bool],
    get_joints_rad: Callable[[], list[float]],
    get_pose_xyzrpy: Callable[[], list[float]],
    settle_s: float,
    should_stop: Callable[[], bool],
) -> None:
    """
    Closed-loop short refinement before gripper close.
    Uses current FK pose error and re-targets joints toward grasp posture.
    """
    max_iters = int(os.environ.get("DEXIA_SCENARIO_REFINE_ITERS", "4"))
    tol_xy = float(os.environ.get("DEXIA_SCENARIO_REFINE_XY_TOL_M", "0.015"))
    tol_z = float(os.environ.get("DEXIA_SCENARIO_REFINE_Z_TOL_M", "0.018"))
    for _ in range(max(0, max_iters)):
        if should_stop():
            return
        curp = get_pose_xyzrpy()
        if len(curp) < 3:
            return
        ex = float(tx) - float(curp[0])
        ey = float(ty) - float(curp[1])
        ez = float(tz) - float(curp[2])
        if math.hypot(ex, ey) <= tol_xy and abs(ez) <= tol_z:
            return
        curj = [float(v) for v in get_joints_rad()[:6]]
        q_des = _pose_to_joint_target(x=tx, y=ty, z=tz, current_j=curj, phase="grasp")
        # Blend target to avoid oscillation; increase aggressiveness when far.
        alpha_min = float(os.environ.get("DEXIA_SCENARIO_REFINE_ALPHA_MIN", "0.45"))
        alpha_max = float(os.environ.get("DEXIA_SCENARIO_REFINE_ALPHA_MAX", "0.9"))
        dxy = math.hypot(ex, ey)
        alpha = alpha_min + (alpha_max - alpha_min) * min(1.0, dxy / max(1e-6, 0.07))
        q_next = [curj[i] + alpha * (q_des[i] - curj[i]) for i in range(6)]
        # Force base yaw correction from direct target bearing.
        yaw_target = _scenario_base_target_angle(tx, ty, curj[0])
        q_next[0] = curj[0] + alpha * (yaw_target - curj[0])
        q_next[0] = _clip_j1(q_next[0])
        q_next[1] = _clip_arm_quarter(q_next[1])
        q_next[2] = _clip_arm_quarter(q_next[2])
        on_move_joints(q_next)
        time.sleep(max(0.03, settle_s))


def execute_program(
    program: list[dict[str, Any]],
    on_move_joints: Callable[[list[float]], bool],
    on_move_pose: Callable[[list[float]], bool],
    on_gripper: Callable[[str], bool],
    should_stop: Callable[[], bool],
    on_step: Optional[Callable[[int, dict[str, Any]], None]] = None,
    context: Optional[dict[str, Any]] = None,
    *,
    get_pose_xyzrpy: Optional[Callable[[], list[float]]] = None,
    on_stop_robot: Optional[Callable[[], None]] = None,
    get_joints_rad: Optional[Callable[[], list[float]]] = None,
    on_sim_object: Optional[Callable[[dict[str, Any]], None]] = None,
) -> None:
    """Execute a program list; supports AST logic, variables, loops, and beginner {action:...} steps."""
    if context is None:
        context = {}

    # Enforce strict sequential execution: if a move/gripper action reports failure,
    # stop the program immediately (no overlap / no next step).
    _raw_move_joints = on_move_joints
    _raw_move_pose = on_move_pose
    _raw_gripper = on_gripper

    def _mark_failed(msg: str) -> None:
        context["__dexia_motion_failed"] = True
        context["__dexia_motion_failed_msg"] = msg
        if on_stop_robot is not None:
            try:
                on_stop_robot()
            except Exception:
                pass

    def _move_joints(q: list[float]) -> bool:
        ok = bool(_raw_move_joints([float(v) for v in q]))
        if not ok:
            _mark_failed("Mouvement articulaire non atteint (feedback).")
        return ok

    def _move_pose(p: list[float]) -> bool:
        ok = bool(_raw_move_pose([float(v) for v in p]))
        if not ok:
            _mark_failed("Mouvement cartésien non atteint (feedback).")
        return ok

    def _grip(cmd: str) -> bool:
        ok = bool(_raw_gripper(str(cmd)))
        if not ok:
            _mark_failed("Commande pince en échec (feedback).")
        return ok

    on_move_joints = _move_joints
    on_move_pose = _move_pose
    on_gripper = _grip

    i = 0
    while i < len(program):
        if should_stop() or bool(context.get("__dexia_motion_failed")):
            return
        step = program[i]
        if on_step:
            on_step(i, step)

        # ——— Blocs débutants (Blockly JSON : { "action": "..." }) ———
        if isinstance(step, dict) and step.get("action"):
            act = str(step["action"])
            if act == "open_gripper":
                if not on_gripper("open"):
                    return
                time.sleep(0.12)
            elif act == "close_gripper":
                if not on_gripper("close"):
                    return
                time.sleep(0.12)
            elif act == "wait":
                duration = float(step.get("time", step.get("duration", 1.0)))
                t0 = time.time()
                while time.time() - t0 < duration:
                    if should_stop():
                        return
                    time.sleep(0.02)
            elif act == "move":
                x = float(step.get("x", 0.2))
                y = float(step.get("y", 0.0))
                z = float(step.get("z", 0.15))
                if get_pose_xyzrpy is not None:
                    cur = get_pose_xyzrpy()
                    if len(cur) >= 6:
                        if not on_move_pose(
                            [x, y, z, float(cur[3]), float(cur[4]), float(cur[5])]
                        ):
                            return
                    else:
                        if not on_move_pose([x, y, z, 0.0, 0.0, 0.0]):
                            return
                else:
                    if not on_move_pose([x, y, z, 0.0, 0.0, 0.0]):
                        return
            elif act == "move_up":
                dz = float(step.get("step", 0.02))
                if get_pose_xyzrpy is None:
                    raise ValueError("move_up nécessite get_pose_xyzrpy (pose courante)")
                p = [float(v) for v in get_pose_xyzrpy()[:6]]
                p[2] += dz
                if not on_move_pose(p):
                    return
            elif act == "move_down":
                dz = float(step.get("step", 0.02))
                if get_pose_xyzrpy is None:
                    raise ValueError("move_down nécessite get_pose_xyzrpy (pose courante)")
                p = [float(v) for v in get_pose_xyzrpy()[:6]]
                p[2] -= dz
                if not on_move_pose(p):
                    return
            elif act == "pick_object":
                settle = float(os.environ.get("DEXIA_SCENARIO_SETTLE_S", "0.12"))
                lift = float(os.environ.get("DEXIA_PICK_RETREAT_Z", "0.10"))
                shape = str(step.get("shape", "any"))
                color = str(step.get("color", "any"))
                if get_pose_xyzrpy is not None and _scenario_use_moveit_pose_path():
                    tx, ty, tz = _scenario_pick_target_xyz(shape, color)
                    cur = get_pose_xyzrpy()
                    if len(cur) >= 6:
                        align_hover, hover, grasp = _scenario_pick_waypoints(
                            tx=tx, ty=ty, tz=tz, cur_xyzrpy=cur
                        )
                        context["__scenario_start_pose"] = [float(v) for v in cur[:6]]
                        if not _move_pose_step(
                            on_move_pose,
                            align_hover,
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                        if not _move_pose_step(
                            on_move_pose,
                            hover,
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                        if not _move_pose_step(
                            on_move_pose,
                            grasp,
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                # Fallback pilotage articulaire si MoveIt pose indisponible.
                elif get_joints_rad is not None and get_pose_xyzrpy is not None:
                    tx, ty, _tz = _scenario_pick_target_xyz(shape, color)
                    curj = [float(v) for v in get_joints_rad()[:6]]
                    context["__scenario_start_joints"] = list(curj)
                    q_app = _pose_to_joint_target(x=tx, y=ty, z=_tz, current_j=curj, phase="approach")
                    if not on_move_joints(q_app):
                        return
                    time.sleep(settle)
                    if should_stop():
                        return
                    q_grasp = _pose_to_joint_target(x=tx, y=ty, z=_tz, current_j=q_app, phase="grasp")
                    if not on_move_joints(q_grasp):
                        return
                    time.sleep(settle)
                    if should_stop():
                        return
                    _refine_joint_grasp_alignment(
                        tx=tx,
                        ty=ty,
                        tz=_tz,
                        on_move_joints=on_move_joints,
                        get_joints_rad=get_joints_rad,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        settle_s=settle,
                        should_stop=should_stop,
                    )
                if not on_gripper("close"):
                    return
                time.sleep(max(0.18, settle))
                if should_stop():
                    return
                if get_pose_xyzrpy is not None and _scenario_use_moveit_pose_path():
                    cur2 = get_pose_xyzrpy()
                    if len(cur2) >= 6:
                        tx, ty, _tz = _scenario_pick_target_xyz(shape, color)
                        rr2, pp2, yy2 = _pick_place_rpy_for_target(tx, ty, cur2)
                        if not _move_pose_step(
                            on_move_pose,
                            [float(cur2[0]), float(cur2[1]), max(float(cur2[2]) + lift, float(cur2[2]) + 0.04), rr2, pp2, yy2],
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                elif get_joints_rad is not None and get_pose_xyzrpy is not None:
                    curj2 = [float(v) for v in get_joints_rad()[:6]]
                    tx, ty, _tz = _scenario_pick_target_xyz(shape, color)
                    q_lift = _pose_to_joint_target(x=tx, y=ty, z=_tz, current_j=curj2, phase="lift")
                    on_move_joints(q_lift)
                    time.sleep(settle)
                    if should_stop():
                        return
                elif get_pose_xyzrpy is not None:
                    cur2 = get_pose_xyzrpy()
                    if len(cur2) >= 6:
                        rx, ry, rz = float(cur2[0]), float(cur2[1]), float(cur2[2])
                        on_move_pose(
                            [
                                rx,
                                ry,
                                max(rz + lift, rz + 0.04),
                                float(cur2[3]),
                                float(cur2[4]),
                                float(cur2[5]),
                            ]
                        )
                        time.sleep(settle)
                        if should_stop():
                            return
            elif act == "place_object":
                settle = float(os.environ.get("DEXIA_SCENARIO_SETTLE_S", "0.12"))
                pre_clear = float(os.environ.get("DEXIA_PLACE_APPROACH_CLEARANCE_Z", "0.10"))
                drop_extra_z = float(os.environ.get("DEXIA_PLACE_DROP_EXTRA_Z", "0.02"))
                where = str(step.get("where", step.get("placement", "front")))
                px = float(step.get("x", step.get("px", 0.28)))
                py = float(step.get("y", step.get("py", 0.1)))
                pz = float(step.get("z", step.get("pz", 0.12)))
                if get_pose_xyzrpy is not None and _scenario_use_moveit_pose_path():
                    cur = get_pose_xyzrpy()
                    if len(cur) >= 6:
                        pose = _apply_place_offset(cur, where, px=px, py=py, pz=pz)
                        tx, ty, tz = float(pose[0]), float(pose[1]), float(pose[2])
                        rr, pp, yy = _pick_place_rpy_for_target(tx, ty, cur)
                        pre_z = max(float(cur[2]) + 0.02, tz + pre_clear)
                        if not _move_pose_step(
                            on_move_pose,
                            [tx, ty, pre_z, rr, pp, yy],
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                        if not _move_pose_step(
                            on_move_pose,
                            [tx, ty, tz + drop_extra_z, rr, pp, yy],
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                elif get_joints_rad is not None and get_pose_xyzrpy is not None:
                    cur_pose = get_pose_xyzrpy()
                    if len(cur_pose) >= 6:
                        tx, ty = _resolve_place_xy(where, cur_pose, px, py, pz)
                        curj = [float(v) for v in get_joints_rad()[:6]]
                        q_app = _pose_to_joint_target(x=tx, y=ty, z=pz, current_j=curj, phase="place_approach")
                        on_move_joints(q_app)
                        time.sleep(settle)
                        if should_stop():
                            return
                        q_drop = _pose_to_joint_target(x=tx, y=ty, z=pz, current_j=q_app, phase="place_drop")
                        on_move_joints(q_drop)
                        time.sleep(settle)
                        if should_stop():
                            return
                on_gripper("open")
                time.sleep(max(0.18, settle))
                if should_stop():
                    return
                if get_pose_xyzrpy is not None and _scenario_use_moveit_pose_path():
                    curp = get_pose_xyzrpy()
                    if len(curp) >= 6:
                        if not _move_pose_step(
                            on_move_pose,
                            [float(curp[0]), float(curp[1]), float(curp[2]) + lift, float(curp[3]), float(curp[4]), float(curp[5])],
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                    start_p = context.get("__scenario_start_pose")
                    if isinstance(start_p, list) and len(start_p) >= 6:
                        if not _move_pose_step(
                            on_move_pose,
                            [float(v) for v in start_p[:6]],
                            settle_s=settle,
                            should_stop=should_stop,
                        ):
                            return
                elif get_joints_rad is not None and get_pose_xyzrpy is not None:
                    cur_pose2 = get_pose_xyzrpy()
                    if len(cur_pose2) >= 6:
                        tx2, ty2 = _resolve_place_xy(where, cur_pose2, px, py, pz)
                        curj2 = [float(v) for v in get_joints_rad()[:6]]
                        q_lift = _pose_to_joint_target(x=tx2, y=ty2, z=pz, current_j=curj2, phase="place_lift")
                        on_move_joints(q_lift)
                        time.sleep(settle)
                        if should_stop():
                            return
                    start_j = context.get("__scenario_start_joints")
                    if isinstance(start_j, list) and len(start_j) >= 6:
                        on_move_joints([float(v) for v in start_j[:6]])
                        time.sleep(settle)
                        if should_stop():
                            return
                if not bool(step.get("skip_safe_retreat", False)) and os.environ.get(
                    "DEXIA_PLACE_OBJECT_AUTO_SAFE", "1"
                ).strip().lower() in ("1", "true", "yes", "on"):
                    if get_joints_rad is not None:
                        # Keep a logical neutral orientation after cycle.
                        curj3 = [float(v) for v in get_joints_rad()[:6]]
                        q_safe = [0.0, 0.12, -0.36, curj3[3], curj3[4], curj3[5]]
                        on_move_joints(q_safe)
                        time.sleep(settle)
                    else:
                        on_move_pose(_scenario_safe_pose())
                        time.sleep(settle)
            elif act == "home_position":
                # Aligné sur le bouton Home de l’UI : posture de référence (rad).
                on_move_joints([0.0] * 6)
            elif act == "safe_position":
                on_move_pose([0.15, 0.0, 0.35, 0.0, float(math.pi) * 0.25, 0.0])
            elif act == "stop_robot":
                if on_stop_robot is not None:
                    on_stop_robot()
                return
            elif act == "repeat":
                count = int(step.get("count", 1))
                inner = step.get("steps")
                if not isinstance(inner, list):
                    inner = []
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
                        context,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        on_stop_robot=on_stop_robot,
                        get_joints_rad=get_joints_rad,
                        on_sim_object=on_sim_object,
                    )
            elif act == "set_joint_deg":
                j = int(step.get("joint", 1))
                deg = float(step.get("deg", step.get("degrees", 0.0)))
                if get_joints_rad is None:
                    raise ValueError("set_joint_deg nécessite l’accès aux articulations (mode robot / simu).")
                if j < 1 or j > 6:
                    raise ValueError("Le numéro de joint doit être entre 1 et 6.")
                jr = get_joints_rad()
                q = [float(jr[k]) if k < len(jr) else 0.0 for k in range(6)]
                q[j - 1] = math.radians(deg)
                on_move_joints(q)
                time.sleep(0.06)
            elif act == "read_joints":
                if get_joints_rad is not None:
                    jr = get_joints_rad()
                    for k in range(6):
                        rad = float(jr[k]) if k < len(jr) else 0.0
                        context[f"joint_{k + 1}_deg"] = round(math.degrees(rad), 4)
                time.sleep(0.05)
            elif act == "add_sim_cylinder_blue":
                if on_sim_object is not None:
                    on_sim_object(
                        clamp_simulation_object_for_gripper(dict(_sim_object_presets()["cylinder_blue"]))
                    )
                time.sleep(0.02)
            elif act == "add_sim_cube_red":
                if on_sim_object is not None:
                    on_sim_object(
                        clamp_simulation_object_for_gripper(dict(_sim_object_presets()["cube_red"]))
                    )
                time.sleep(0.02)
            elif act == "add_sim_sphere_green":
                if on_sim_object is not None:
                    on_sim_object(
                        clamp_simulation_object_for_gripper(dict(_sim_object_presets()["sphere_green"]))
                    )
                time.sleep(0.02)
            elif act == "add_sim_custom":
                if on_sim_object is None:
                    pass
                else:
                    shape = str(step.get("shape", "box")).lower()
                    if shape not in ("box", "sphere", "cylinder"):
                        shape = "box"
                    r = max(0.0, min(1.0, float(step.get("r", 128)) / 255.0))
                    g = max(0.0, min(1.0, float(step.get("g", 128)) / 255.0))
                    b = max(0.0, min(1.0, float(step.get("b", 128)) / 255.0))
                    cx = float(step.get("x", 0.35))
                    cy = float(step.get("y", 0.09))
                    cz = float(step.get("z", 0.15))
                    spec: dict[str, Any] = {"kind": shape, "rgb": [r, g, b], "center": [cx, cy, cz]}
                    if shape == "box":
                        spec["half"] = max(0.0015, float(step.get("size", 0.0096)))
                    elif shape == "sphere":
                        spec["radius"] = max(0.0015, float(step.get("size", 0.0096)))
                    else:
                        spec["radius"] = max(0.0015, float(step.get("radius", 0.0095)))
                        spec["height"] = max(0.006, float(step.get("height", 0.048)))
                    on_sim_object(clamp_simulation_object_for_gripper(spec))
                time.sleep(0.02)
            else:
                pass
            i += 1
            continue

        stype = step.get("type")

        if stype == ProgramStepType.MOVE.value or stype == "move_joints":
            joints = step.get("joints")
            if not isinstance(joints, list) or len(joints) < 6:
                raise ValueError(f"Invalid joints at step {i}")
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
                    context,
                    get_pose_xyzrpy=get_pose_xyzrpy,
                    on_stop_robot=on_stop_robot,
                    get_joints_rad=get_joints_rad,
                    on_sim_object=on_sim_object,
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
                    execute_program(
                        [dict(s) for s in inner],
                        on_move_joints,
                        on_move_pose,
                        on_gripper,
                        should_stop,
                        on_step,
                        context,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        on_stop_robot=on_stop_robot,
                        get_joints_rad=get_joints_rad,
                        on_sim_object=on_sim_object,
                    )
            else:
                else_inner = step.get("else_steps")
                if isinstance(else_inner, list) and else_inner:
                    execute_program(
                        [dict(s) for s in else_inner],
                        on_move_joints,
                        on_move_pose,
                        on_gripper,
                        should_stop,
                        on_step,
                        context,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        on_stop_robot=on_stop_robot,
                        get_joints_rad=get_joints_rad,
                        on_sim_object=on_sim_object,
                    )
                    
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
                    execute_program(
                        [dict(s) for s in inner],
                        on_move_joints,
                        on_move_pose,
                        on_gripper,
                        should_stop,
                        on_step,
                        context,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        on_stop_robot=on_stop_robot,
                        get_joints_rad=get_joints_rad,
                        on_sim_object=on_sim_object,
                    )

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
                    execute_program(
                        [dict(s) for s in inner],
                        on_move_joints,
                        on_move_pose,
                        on_gripper,
                        should_stop,
                        on_step,
                        context,
                        get_pose_xyzrpy=get_pose_xyzrpy,
                        on_stop_robot=on_stop_robot,
                        get_joints_rad=get_joints_rad,
                        on_sim_object=on_sim_object,
                    )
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
