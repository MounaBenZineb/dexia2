"""Limites des objets de la scène 3D locale : alignées sur l’ouverture max. du gripper."""

from __future__ import annotations

import os
from typing import Any

# Même défaut que `DexiaRobotController` / URDF (`gripper_m` plafonné à 0.02 m).
_DEFAULT_GRIPPER_OPEN_M = 0.02


def max_gripper_opening_m() -> float:
    """Ouverture maximale de la pince (m), depuis l’environnement ou défaut DeXia."""
    return max(0.001, float(os.environ.get("DEXIA_GRIPPER_OPEN", str(_DEFAULT_GRIPPER_OPEN_M))))


def clamp_simulation_object_for_gripper(
    spec: dict[str, Any],
    *,
    margin: float = 0.98,
) -> dict[str, Any]:
    """
    Réduit les dimensions pour que l’objet reste saisissable (pick & place).

    Règle : encombrement « dans la pince » ≤ ouverture × marge (défaut 98 %).
    - Cube : arête = 2 × half.
    - Sphère : diamètre = 2 × radius.
    - Cylindre : diamètre = 2 × radius (comme la sphère) ; la hauteur peut être plus
      grande (objet allongé saisissable sur la longueur), plafonnée pour la scène 3D.
    """
    g = max_gripper_opening_m() * float(max(0.5, min(1.0, margin)))
    kind = str(spec.get("kind", "sphere")).lower()

    if kind == "box":
        half_max = g * 0.5
        h = float(spec.get("half", spec.get("size", half_max)))
        spec["half"] = max(0.0015, min(h, half_max))
    elif kind == "sphere":
        r_max = g * 0.5
        r = float(spec.get("radius", spec.get("size", r_max)))
        spec["radius"] = max(0.0015, min(r, r_max))
    elif kind == "cylinder":
        r_max = g * 0.5
        # Hauteur : barre / doigté — diamètre reste la contrainte principale de prise.
        h_max = min(0.07, max(g * 2.5, g))
        r = float(spec.get("radius", r_max))
        h = float(spec.get("height", h_max))
        spec["radius"] = max(0.0015, min(r, r_max))
        spec["height"] = max(0.006, min(h, h_max))
    return spec
