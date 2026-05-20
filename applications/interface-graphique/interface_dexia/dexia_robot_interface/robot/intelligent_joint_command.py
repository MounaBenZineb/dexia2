"""Parse les commandes vocales / texte : articulations, pince, vitesse (lent / normal / rapide)."""

from __future__ import annotations

import json
import re
from typing import Any, Optional

import math

# Modificateur en fin de phrase : « … très lentement », « … plus vite »
_SPEED_TAIL = re.compile(
    r"\s+(très\s+lentement|tres\s+lentement|très\s+lent|tres\s+lent|"
    r"lentement|doucement|rapidement|très\s+vite|tres\s+vite|"
    r"plus\s+vite|plus\s+lent|pas\s+vite|moins\s+vite)\s*$",
    re.IGNORECASE,
)


def _preset_from_speed_tail(group: str) -> Optional[str]:
    wl = group.strip().lower()
    if re.search(
        r"(pas|moins)\s+vite|plus\s+lent|lentement|doucement|très\s+lent|tres\s+lent",
        wl,
    ):
        return "slow"
    if re.search(r"plus\s+vite|très\s+vite|tres\s+vite|rapidement", wl):
        return "fast"
    if "lent" in wl and "vite" not in wl:
        return "slow"
    if "vite" in wl:
        return "fast"
    return None


def normalize_motion_preset(value: Any) -> Optional[str]:
    """Normalise FR/EN → ``slow`` | ``normal`` | ``fast``."""

    if value is None:
        return None
    t = str(value).strip().lower()
    aliases = {
        "lent": "slow",
        "lente": "slow",
        "lentement": "slow",
        "lenteur": "slow",
        "rapide": "fast",
        "vite": "fast",
        "rapidement": "fast",
        "normale": "normal",
        "normal": "normal",
        "standard": "normal",
        "moyen": "normal",
        "slow": "slow",
        "fast": "fast",
        "normal": "normal",
    }
    return aliases.get(t, t if t in ("slow", "normal", "fast") else None)


def _strip_trailing_speed_modifier(text: str) -> tuple[str, Optional[str]]:
    m = _SPEED_TAIL.search(text)
    if not m:
        return text, None
    pr = _preset_from_speed_tail(m.group(1))
    return text[: m.start()].strip(), pr


def _try_darja_speed_nudge(low: str) -> Optional[int]:
    """Tunisien oral écrit en latin : « na9es fi(l) vitesse » → -1 ; « zid fi(l) vitesse » → +1."""

    s = (low or "").strip().lower()
    if not s:
        return None
    # ناقص في الفيتاس — un cran plus lent (reste sur slow si déjà au minimum)
    # Plus long d'abord : « fil » sinon « fi » mange les deux lettres de « fil ».
    if re.search(
        r"\b(?:na9es|n9es|na9is|n9is|naqes|na9asse|nqes)\s+(?:fil|fi|fel|f)\s*(?:el\s+|al\s+|l['ʼ])?vitesse\b",
        s,
    ) or re.search(r"\b(?:na9es|n9es|naqes)\s+vitesse\b", s):
        return -1
    # زيد في الفيتاس — un cran plus vite
    if re.search(
        r"\b(?:zid|zed|zeyid|ziyid)\s+(?:fil|fi|fel|f)\s*(?:el\s+|al\s+|l['ʼ])?vitesse\b",
        s,
    ) or re.search(r"\b(?:zid|zed)\s+vitesse\b", s):
        return 1
    return None


def _try_speed_preset_only(low: str) -> Optional[str]:
    """Phrase uniquement vitesse (pas de joint / pince / angle)."""

    if re.search(
        r"(joint\s*\d|articulation\s*\d|pince|gripper|\d+\s*°|\d+\s*deg|\d+\s*mm\b)",
        low,
    ):
        return None
    if re.search(
        r"\b(plus\s+lent|ralentis|ralentir|très\s+lent|tres\s+lent|lentement|doucement|"
        r"moins\s+vite|pas\s+vite|vitesse\s+lente|très\s+doucement|tres\s+doucement)\b",
        low,
    ):
        return "slow"
    if re.search(
        r"\b(plus\s+vite|plus\s+rapide|accélère|accelere|rapidement|vitesse\s+rapide)\b",
        low,
    ):
        return "fast"
    if re.search(
        r"\b(vitesse\s+normale|vitesse\s+standard|normalement|vitesse\s+moyenne)\b",
        low,
    ):
        return "normal"
    return None


def _is_home_command(low: str) -> bool:
    """Commande retour position initiale (home/reset)."""

    s = (low or "").strip().lower()
    if not s:
        return False
    # Évite de confondre avec une commande explicite d’articulation.
    if re.search(r"(joint\s*\d|articulation\s*\d)", s):
        return False
    return bool(
        re.search(
            r"\b("
            r"reviens|revient|retour|rentre|reset|réinitialise|reinitialise|"
            r"position\s+initiale|position\s+de\s+depart|position\s+de\s+départ|"
            r"home|go\s+home|"
            r"mets?\s+tout\s+à\s+z[eé]ro|tout\s+à\s+0|tous\s+les\s+joints?\s+à\s+0|"
            r"remet\s+à\s+z[eé]ro"
            r")\b",
            s,
        )
    )


def parse_voice_joint_deg_command(text: str) -> Optional[tuple[int, float]]:
    """Retourne ``(numéro_articulation_1..6, angle_degrés)`` ou ``None``."""

    s = (text or "").strip()
    if not s:
        return None

    patterns = (
        re.compile(
            r"(?:met(?:tre)?|mets|place|r[èe]gle)\s+(?:le\s+)?(?:joint|articulation)\s*(\d)\s+"
            r"(?:à|a|sur|vers)\s*([+-]?\d+(?:[.,]\d+)?)\s*(?:degr[ée]s?|deg|°)?",
            re.IGNORECASE,
        ),
        re.compile(
            r"(?:joint|articulation)\s*(\d)\s*(?:[:=àa]\s*|à\s+|a\s+)([+-]?\d+(?:[.,]\d+)?)\s*(?:degr[ée]s?|deg|°)?",
            re.IGNORECASE,
        ),
        re.compile(
            r"set\s+joint\s*(\d)\s+to\s+([+-]?\d+(?:[.,]\d+)?)\s*(?:degrees|deg)?",
            re.IGNORECASE,
        ),
    )

    for rx in patterns:
        m = rx.search(s)
        if not m:
            continue
        try:
            j = int(m.group(1))
            deg = float(str(m.group(2)).replace(",", "."))
        except (ValueError, IndexError):
            continue
        if 1 <= j <= 6:
            return j, deg
    return None


def parse_voice_robot_text_command(text: str) -> Optional[dict[str, Any]]:
    """Interprète une phrase → joint_deg, gripper_*, speed_preset, + motion_preset optionnel."""

    raw_in = (text or "").strip()
    if not raw_in:
        return None

    stripped, tail_preset = _strip_trailing_speed_modifier(raw_in)
    low = stripped.lower()

    # Darja : « na9es fil vitesse » / « zid fil vitesse » (sans joint / pince / angle sur la même ligne)
    _darja_excl = re.compile(
        r"(joint\s*\d|articulation\s*\d|pince|gripper|\d+\s*°|\d+\s*deg|\d+\s*mm\b)",
        re.IGNORECASE,
    )
    if not _darja_excl.search(raw_in):
        dj = _try_darja_speed_nudge(raw_in.lower())
        if dj is not None:
            return {"kind": "speed_nudge", "delta": dj}

    if not stripped:
        sp = _try_speed_preset_only(raw_in.lower())
        if sp is not None:
            return {"kind": "speed_preset", "preset": sp}
        return None

    # Phrases uniquement « vitesse » (pas « met le joint … lentement » déjà couvert par tail_preset).
    sp_only = _try_speed_preset_only(low)
    if sp_only is not None and tail_preset is None:
        return {"kind": "speed_preset", "preset": sp_only}

    # --- Home / reset ---
    if _is_home_command(low):
        out: dict[str, Any] = {"kind": "home"}
        if tail_preset:
            out["motion_preset"] = tail_preset
        return out

    # --- Pince : ouvrir / fermer ---
    if re.search(
        r"(?:^|\b)(?:ouvre|ouvrir|ouvert|max(?:imum)?)\s+(?:la\s+)?(?:pince|gripper)\b",
        low,
    ) or re.search(r"\bopen\s+(?:the\s+)?gripper\b", low):
        out: dict[str, Any] = {"kind": "gripper_open"}
        if tail_preset:
            out["motion_preset"] = tail_preset
        return out
    if re.search(
        r"(?:^|\b)(?:ferme|fermer|fermée?)\s+(?:la\s+)?(?:pince|gripper)\b",
        low,
    ) or re.search(r"\bclose\s+(?:the\s+)?gripper\b", low):
        out = {"kind": "gripper_close"}
        if tail_preset:
            out["motion_preset"] = tail_preset
        return out

    mm = re.search(
        r"(?:pince|gripper)(?:\s+(?:à|a|sur|vers|:|=))?\s*(\d+(?:[.,]\d+)?)\s*(?:mm|millim)",
        stripped,
        re.IGNORECASE,
    )
    if mm:
        try:
            v = float(mm.group(1).replace(",", ".")) / 1000.0
            out = {"kind": "gripper_m", "position_m": min(0.02, max(0.0, v))}
            if tail_preset:
                out["motion_preset"] = tail_preset
            return out
        except ValueError:
            pass

    m_m = re.search(
        r"(?:pince|gripper)\s+(?:à|a|sur)?\s*(\d+[.,]\d+)\s*m\b",
        low,
    )
    if m_m:
        try:
            v = float(m_m.group(1).replace(",", "."))
            out = {"kind": "gripper_m", "position_m": min(0.02, max(0.0, v))}
            if tail_preset:
                out["motion_preset"] = tail_preset
            return out
        except ValueError:
            pass

    jdeg = parse_voice_joint_deg_command(stripped)
    if jdeg is not None:
        out = {"kind": "joint_deg", "joint": jdeg[0], "deg": jdeg[1]}
        if tail_preset:
            out["motion_preset"] = tail_preset
        return out
    return None


def parse_intelligent_goal_json(payload: str) -> Optional[dict[str, Any]]:
    """JSON ROS / voix : joint, pince, réglage vitesse."""

    raw = (payload or "").strip()
    if not raw:
        return None
    try:
        d = json.loads(raw)
    except json.JSONDecodeError:
        return None
    if not isinstance(d, dict):
        return None

    mp_opt = normalize_motion_preset(
        d.get("motion_preset", d.get("preset_motion", d.get("speed_preset")))
    )

    typ = str(d.get("type", "")).strip().lower()
    if typ in ("speed_preset", "motion_speed", "set_speed"):
        pr = normalize_motion_preset(d.get("preset", d.get("speed")))
        if pr is not None:
            return {"kind": "speed_preset", "preset": pr}
        return None

    if typ in ("speed_nudge", "nudge_speed", "darja_speed"):
        raw_d = d.get("delta", d.get("direction", d.get("step")))
        try:
            di = int(raw_d)
        except (TypeError, ValueError):
            return None
        if di in (-1, 1):
            return {"kind": "speed_nudge", "delta": di}
        return None

    def _attach_preset(out: dict[str, Any]) -> dict[str, Any]:
        if mp_opt is not None:
            out["motion_preset"] = mp_opt
        return out

    if typ in ("home", "go_home", "reset_pose", "reset", "initial_pose"):
        return _attach_preset({"kind": "home"})

    if typ in ("gripper_open", "open_gripper"):
        return _attach_preset({"kind": "gripper_open"})
    if typ in ("gripper_close", "close_gripper"):
        return _attach_preset({"kind": "gripper_close"})
    if typ == "gripper_m" or d.get("gripper_m") is not None:
        pm = d.get("position_m", d.get("gripper_m"))
        if pm is not None:
            try:
                return _attach_preset({"kind": "gripper_m", "position_m": float(pm)})
            except (TypeError, ValueError):
                return None

    j = d.get("joint", d.get("j"))
    deg = d.get("deg", d.get("angle_deg", d.get("degrees")))
    pm7 = d.get("position_m")
    if j is not None and pm7 is not None:
        try:
            if int(j) == 7:
                return _attach_preset({"kind": "gripper_m", "position_m": float(pm7)})
        except (TypeError, ValueError):
            pass

    if j is not None and deg is not None:
        try:
            ji = int(j)
            dg = float(deg)
        except (TypeError, ValueError):
            return None
        if 1 <= ji <= 6:
            return _attach_preset({"kind": "joint_deg", "joint": ji, "deg": dg})
    return None


def parse_intelligent_joint_goal_json(payload: str) -> Optional[tuple[int, float]]:
    """Compatibilité : seulement objectifs ``joint`` + ``deg`` (1–6)."""

    g = parse_intelligent_goal_json(payload)
    if g and g.get("kind") == "joint_deg":
        return int(g["joint"]), float(g["deg"])
    return None


def joint_goal_tuple_to_json(joint_one_based: int, angle_deg: float) -> str:
    return json.dumps({"joint": int(joint_one_based), "deg": float(angle_deg)})


def deg_to_rad_safe(angle_deg: float) -> float:
    return float(math.radians(angle_deg))
