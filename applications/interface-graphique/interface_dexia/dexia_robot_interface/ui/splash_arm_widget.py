"""Splash Dexia : bras 6 axes + pince, pick-and-place fluide (QPainter ~60 Hz)."""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, QElapsedTimer, QTimer
from PySide6.QtGui import (
    QBrush,
    QColor,
    QFont,
    QFontMetricsF,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QRadialGradient,
)
from PySide6.QtWidgets import QWidget


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
    if edge1 <= edge0:
        return 1.0 if x >= edge0 else 0.0
    t = max(0.0, min(1.0, (x - edge0) / (edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def _smootherstep01(t: float) -> float:
    """Courbe 0–1 très douce (Perlin), pour trajectoires articulaires."""
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6.0 - 15.0) + 10.0)


def _mix(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _fk_arm_points(
    cx: float,
    cy: float,
    scale: float,
    link_mul: float,
    base_deg: float,
    sh_deg: float,
    el_deg: float,
    wr1_deg: float,
    wr2_deg: float,
    wr3_deg: float,
    grip: float,
) -> tuple[list[tuple[float, float]], float, float, float, float]:
    """Chaîne 6R : orientation outil entièrement portée par les axes (flexion naturelle)."""

    def rot(x: float, y: float, ang: float) -> tuple[float, float]:
        r = math.radians(ang)
        return x * math.cos(r) - y * math.sin(r), x * math.sin(r) + y * math.cos(r)

    rad_base = math.radians(base_deg)
    cos_b = math.cos(rad_base)
    sin_b = math.sin(rad_base)

    L1, L2, L3, L4, L5, L6 = (
        46 * scale * link_mul,
        54 * scale * link_mul,
        42 * scale * link_mul,
        26 * scale * link_mul,
        17 * scale * link_mul,
        12 * scale * link_mul,
    )

    x0, y0 = cx, cy
    # Repère d’épaule : éviter ang1 ≈ −90° qui envoie le premier maillon « droit vers le haut ».
    # Vecteur « haut » du plan épaule plus penché + biais : silhouette en C / bras pliable.
    u1x, u1y = sin_b * 0.44 + cos_b * 0.79, -0.54
    n1 = math.hypot(u1x, u1y)
    u1x, u1y = u1x / n1, u1y / n1
    _sh_iso_bias = 30.0
    ang1 = math.degrees(math.atan2(u1y, u1x)) + sh_deg - 90.0 + _sh_iso_bias
    dx1, dy1 = rot(L1, 0, ang1)
    x1, y1 = x0 + dx1, y0 + dy1

    ang2 = ang1 + el_deg
    dx2, dy2 = rot(L2, 0, ang2)
    x2, y2 = x1 + dx2, y1 + dy2

    ang3 = ang2 + wr1_deg
    dx3, dy3 = rot(L3, 0, ang3)
    x3, y3 = x2 + dx3, y2 + dy3

    ang4 = ang3 + wr2_deg
    dx4, dy4 = rot(L4, 0, ang4)
    x4, y4 = x3 + dx4, y3 + dy4

    ang5 = ang4 + wr3_deg
    dx5, dy5 = rot(L5, 0, ang5)
    x5, y5 = x4 + dx5, y4 + dy5

    ang6 = ang5 + 5.5 * (grip - 0.5)
    dx6, dy6 = rot(L6, 0, ang6)
    x6, y6 = x5 + dx6, y5 + dy6

    pts = [(x0, y0), (x1, y1), (x2, y2), (x3, y3), (x4, y4), (x5, y5), (x6, y6)]
    return pts, x5, y5, x6, y6


# Limites articulaires (deg) — plages type petit manipulateur 6R + marge splash.
_SPLASH_J1_LIM = (-42.0, 42.0)
_SPLASH_J2_LIM = (23.0, 52.0)
_SPLASH_J3_LIM = (-50.0, 14.0)
_SPLASH_J4_LIM = (-12.0, 32.0)
_SPLASH_J5_LIM = (-34.0, 14.0)
_SPLASH_J6_LIM = (-16.0, 14.0)


def _clamp_joint_deg(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def _clamp_splash_chain(
    base: float,
    shoulder: float,
    elbow: float,
    wr1: float,
    wr2: float,
    wr3: float,
) -> tuple[float, float, float, float, float, float]:
    return (
        _clamp_joint_deg(base, *_SPLASH_J1_LIM),
        _clamp_joint_deg(shoulder, *_SPLASH_J2_LIM),
        _clamp_joint_deg(elbow, *_SPLASH_J3_LIM),
        _clamp_joint_deg(wr1, *_SPLASH_J4_LIM),
        _clamp_joint_deg(wr2, *_SPLASH_J5_LIM),
        _clamp_joint_deg(wr3, *_SPLASH_J6_LIM),
    )


def _six_axis_independent_secondary(p: float, t_sec: float) -> tuple[float, float, float, float, float, float]:
    """
    Petits mouvements décorrélés par axe (fréquences / phases différentes) pour
    simuler 6 axes pilotés indépendamment, sans casser la chorégraphie principale.
    """
    tight = max(
        _smoothstep(0.34, 0.42, p) * (1.0 - _smoothstep(0.41, 0.49, p)),
        _smoothstep(0.72, 0.79, p) * (1.0 - _smoothstep(0.77, 0.85, p)),
    )
    amp = 1.0 - 0.72 * tight
    # Chaque axe : paire (freq sur phase p, vitesse lente t_sec) + phase propre
    j1 = amp * 0.58 * math.sin(p * math.tau * 1.05 + t_sec * 0.41 + 0.15)
    j2 = amp * 0.68 * math.sin(p * math.tau * 1.22 + t_sec * 0.36 + 1.05)
    j3 = amp * 0.82 * math.sin(p * math.tau * 0.91 + t_sec * 0.33 + 2.31)
    j4 = amp * 0.88 * math.sin(p * math.tau * 1.34 + t_sec * 0.58 + 0.72)
    j5 = amp * 0.76 * math.sin(p * math.tau * 1.09 + t_sec * 0.49 + 1.88)
    j6 = amp * 0.70 * math.sin(p * math.tau * 1.28 + t_sec * 0.44 + 3.17)
    return j1, j2, j3, j4, j5, j6


def _lerp_keys(times: list[float], values: list[float], u: float) -> float:
    if u <= times[0]:
        return values[0]
    for i in range(1, len(times)):
        if u <= times[i]:
            t0, t1 = times[i - 1], times[i]
            k = 0.0 if t1 <= t0 else (u - t0) / (t1 - t0)
            k = _smootherstep01(k)
            return _mix(values[i - 1], values[i], k)
    return values[-1]


class SplashDexiaArmWidget(QWidget):
    """
    Bras sériel 6R + pince : trajectoire pick-and-place, secondaires par axe,
    limites articulaires et léger lissage pour un rendu plus « robot réel ».
    """

    _CYCLE_SEC = 3.22
    _AXIS_FILTER_ALPHA = 0.24

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setAttribute(Qt.WidgetAttribute.WA_TranslucentBackground)
        self._elapsed = QElapsedTimer()
        self._timer = QTimer(self)
        self._timer.setInterval(16)
        self._timer.timeout.connect(self._tick)
        self._axis_filt: list[float] | None = None

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        self._elapsed.start()
        self._timer.start()
        self._axis_filt = None

    def hideEvent(self, event) -> None:  # noqa: N802
        self._timer.stop()
        super().hideEvent(event)

    def _tick(self) -> None:
        self.update()

    def _phase(self) -> float:
        ms = self._elapsed.elapsed()
        if ms < 0:
            ms = 0
        u = (ms / 1000.0) / self._CYCLE_SEC
        return u - math.floor(u)

    def _pose(
        self, p: float, t_sec: float = 0.0
    ) -> tuple[float, float, float, float, float, float, float, float]:
        """
        Pick & place : PICK (gauche) → prise → levée → PLACE (droite) → dépose → retour.

        Six axes (base + épaule + coude + 3 poignets) : trajectoire clé + couches
        décorrélées (_six_axis_independent_secondary), puis clamp mécanique.
        """
        # 16 poses calées sur : repos → approche → descente pick → prise → levée → vol
        # → au-dessus place → descente place → relâche → retrait → repos.
        t_k = [0.0, 0.07, 0.12, 0.18, 0.26, 0.34, 0.40, 0.46, 0.52, 0.58, 0.64, 0.70, 0.76, 0.82, 0.90, 1.0]
        # Base : balayage plus large pick (gauche) → place (droite) pour lire le déplacement.
        base_k = [-14.0, -12.5, -9.0, -3.0, 5.5, 12.5, 17.0, 18.2, 15.0, 3.5, -12.0, -26.5, -34.5, -30.0, -19.0, -14.0]
        # Épaule : valeurs plus basses au repos = chaîne moins « dressée » (le vrai penché vient du FK).
        sh_k = [40.5, 39.8, 38.8, 41.0, 37.0, 33.5, 31.5, 30.8, 39.0, 41.2, 42.5, 43.0, 40.5, 35.5, 39.5, 40.5]
        # Coude : angle plus négatif = pliure visible (repos et pick).
        el_k = [-40.0, -39.0, -37.0, -24.0, -20.0, -17.5, -19.0, -20.0, -28.0, -33.0, -37.0, -42.0, -39.0, -32.0, -38.0, -40.0]
        # Poignets : enroulement plus marqué au repos.
        wr1_k = [3.8, 3.6, 5.8, 11.0, 17.5, 21.5, 23.5, 24.0, 15.0, 10.5, 11.5, 13.0, 12.0, 8.5, 4.8, 3.8]
        wr2_k = [0.8, 0.6, 2.5, -7.0, -17.0, -23.0, -25.5, -26.0, -11.0, -3.5, 2.5, 5.0, 3.5, 2.5, 1.2, 0.8]
        wr3_k = [-0.5, -0.7, 2.2, -3.5, -7.5, -9.5, -10.0, -10.5, -5.5, 0.5, 3.8, 5.8, 4.8, 3.2, -0.2, -0.5]

        base = _lerp_keys(t_k, base_k, p)
        shoulder = _lerp_keys(t_k, sh_k, p)
        elbow = _lerp_keys(t_k, el_k, p)
        wr1 = _lerp_keys(t_k, wr1_k, p)
        wr2 = _lerp_keys(t_k, wr2_k, p)
        wr3 = _lerp_keys(t_k, wr3_k, p)

        # Approche pick : la base part plus tôt pour qu’on voie le bras « aller chercher » l’objet.
        if 0.06 <= p <= 0.22:
            reach = _smoothstep(0.06, 0.16, p) * (1.0 - _smoothstep(0.18, 0.24, p))
            base += reach * 4.2
            shoulder += reach * 2.1
            elbow += reach * 1.8

        # Pick : survol puis descente très lisible (gros mouvement vers le bas).
        if 0.12 <= p <= 0.32:
            hover_pk = _smoothstep(0.12, 0.21, p) * (1.0 - _smoothstep(0.24, 0.32, p))
            shoulder += hover_pk * 8.6
            elbow += hover_pk * 7.5
            wr1 -= hover_pk * 5.2
            wr2 += hover_pk * 5.8
            base += hover_pk * 1.35
            wr3 += hover_pk * 1.4
        if 0.25 <= p <= 0.50:
            down_pk = _smoothstep(0.25, 0.37, p) * (1.0 - _smoothstep(0.42, 0.51, p))
            shoulder -= down_pk * 11.5
            elbow -= down_pk * 10.0
            wr1 += down_pk * 5.8
            wr2 -= down_pk * 5.0
            wr3 -= down_pk * 3.0
            base += down_pk * 1.05
            # Petit « vivant » pendant la plongée
            bob = math.sin((p - 0.25) / 0.26 * math.pi * 3.2) * down_pk * 0.85
            elbow -= bob * 0.55
            wr3 += bob * 0.9
            wr1 += bob * 0.35

        # Place : survol + descente aussi marqués que le pick.
        if 0.56 <= p <= 0.72:
            hover_pl = _smoothstep(0.56, 0.63, p) * (1.0 - _smoothstep(0.66, 0.72, p))
            shoulder += hover_pl * 7.2
            elbow += hover_pl * 6.2
            wr1 -= hover_pl * 4.5
            wr2 += hover_pl * 5.0
            wr3 += hover_pl * 1.2
        if 0.65 <= p <= 0.84:
            down_pl = _smoothstep(0.65, 0.74, p) * (1.0 - _smoothstep(0.77, 0.85, p))
            shoulder -= down_pl * 10.0
            elbow -= down_pl * 8.5
            wr1 += down_pl * 4.8
            wr2 -= down_pl * 4.2
            wr3 -= down_pl * 2.4
            bobp = math.sin((p - 0.65) / 0.20 * math.pi * 3.0) * down_pl * 0.75
            elbow -= bobp * 0.5
            wr3 += bobp * 0.85
            wr1 += bobp * 0.32

        # Micro « tap » au contact pick (poids / sol)
        if 0.36 <= p <= 0.43:
            tap = math.sin((p - 0.36) / 0.07 * math.pi)
            shoulder += tap * 0.75
            elbow -= tap * 0.55
            base += tap * 0.35

        # Respiration au repos : surtout le coude (pliure qui « respire »).
        if p < 0.12:
            br = _smoothstep(0.0, 0.12, p)
            s0 = math.sin(p * math.tau * 1.8) * (1.0 - br * 0.35)
            shoulder += 0.42 * s0
            elbow -= 0.85 * s0
            wr1 += 0.35 * s0
            wr2 -= 0.28 * s0

        # Micro-amorti juste après fermeture au pick
        if 0.44 <= p <= 0.52:
            st = (p - 0.44) / 0.08
            settle = math.sin(st * math.pi) * 1.1
            wr1 -= settle * 0.5
            wr2 -= settle * 0.38
            wr3 -= settle * 0.26

        # Anticipation avant le swing base pick → place
        if 0.46 <= p <= 0.53:
            ant = math.sin((p - 0.46) / 0.07 * math.pi)
            base -= ant * 4.2
            shoulder += ant * 1.45
            elbow -= ant * 0.9

        # Levée : arc plus haut et plus expressif après la prise
        if 0.488 <= p <= 0.58:
            lift = math.sin((p - 0.488) / 0.092 * math.pi)
            shoulder -= lift * 3.25
            elbow += lift * 2.05
            wr1 += lift * 1.15
            wr3 += lift * 0.55

        # Vol : chaque axe avec sa propre fréquence (évite couplage wr1/wr2 identique).
        if 0.52 <= p <= 0.69:
            tr = (p - 0.52) / 0.17
            base += 1.12 * math.sin(tr * math.pi * 1.09)
            shoulder += 0.62 * math.sin(tr * math.pi * 1.47 + 0.2)
            elbow += 0.38 * math.sin(tr * math.pi * 1.73 + 0.9)
            wr1 += 0.48 * math.sin(tr * math.pi * 2.11 + 0.05)
            wr2 += 0.36 * math.sin(tr * math.pi * 1.84 + 1.1)
            wr3 += 0.28 * math.sin(tr * math.pi * 2.38 + 0.65)

        # Dépose : petit dépassement puis retour rotules
        if 0.73 <= p <= 0.86:
            ov = math.sin((p - 0.73) / 0.13 * math.pi) * 3.35
            wr1 += ov * 0.52
            wr2 += ov * 0.42
            wr3 += ov * 0.32

        # Retrait après dépose : le bras « se relève » avant le home
        if 0.80 <= p <= 0.94:
            ret = _smoothstep(0.80, 0.87, p) * (1.0 - _smoothstep(0.90, 0.94, p))
            shoulder += ret * 4.5
            elbow -= ret * 2.8
            base += ret * 2.2

        # Pince : ouverte à l’approche pick, fermée en transport, ouverte après place
        g_approach = _smootherstep01(_smoothstep(0.18, 0.32, p))
        g_grasp = _smootherstep01(_smoothstep(0.34, 0.46, p))
        g_release = _smootherstep01(_smoothstep(0.74, 0.84, p))
        g_idle = _smootherstep01(_smoothstep(0.84, 0.94, p))
        if p < 0.32:
            grip = _mix(0.05, 0.15, g_approach)
        elif p < 0.46:
            grip = _mix(0.15, 0.96, g_grasp)
        elif p < 0.74:
            grip = 0.96
        elif p < 0.84:
            grip = _mix(0.96, 0.17, g_release)
        else:
            grip = _mix(0.17, 0.07, g_idle)

        # Pièce : apparaît avec la prise au pick, disparaît après relâchement au place
        t_close = _smoothstep(0.32, 0.45, p)
        t_open = _smoothstep(0.72, 0.84, p)
        block_alpha = max(0.0, min(1.0, t_close * (1.0 - t_open) * 1.12))

        dj1, dj2, dj3, dj4, dj5, dj6 = _six_axis_independent_secondary(p, t_sec)
        base += dj1
        shoulder += dj2
        elbow += dj3
        wr1 += dj4
        wr2 += dj5
        wr3 += dj6

        base, shoulder, elbow, wr1, wr2, wr3 = _clamp_splash_chain(
            base, shoulder, elbow, wr1, wr2, wr3
        )

        return base, shoulder, elbow, wr1, wr2, wr3, grip, block_alpha

    def _filter_arm_axes(
        self, base: float, sh: float, el: float, w1: float, w2: float, w3: float
    ) -> tuple[float, float, float, float, float, float]:
        """Lissage léger des angles (continuité / inertie visuelle)."""
        a = self._AXIS_FILTER_ALPHA
        raw = [base, sh, el, w1, w2, w3]
        if self._axis_filt is None:
            self._axis_filt = list(raw)
            return base, sh, el, w1, w2, w3
        for i in range(6):
            self._axis_filt[i] += (raw[i] - self._axis_filt[i]) * a
        return (
            self._axis_filt[0],
            self._axis_filt[1],
            self._axis_filt[2],
            self._axis_filt[3],
            self._axis_filt[4],
            self._axis_filt[5],
        )

    def _axis_micro_oscillation(self, t_sec: float, ph: float) -> tuple[float, float, float, float, float, float]:
        """Hautes fréquences décorrélées par axe (petit bruit servomoteur / compliance)."""
        return (
            0.42 * math.sin(t_sec * 2.05 + ph * math.tau * 0.31 + 0.2),
            0.38 * math.sin(t_sec * 1.88 + ph * math.tau * 0.27 + 1.1),
            0.48 * math.sin(t_sec * 2.22 + ph * math.tau * 0.35 + 2.4),
            0.52 * math.sin(t_sec * 3.12 + ph * math.tau * 0.41 + 0.6),
            0.46 * math.sin(t_sec * 2.78 + ph * math.tau * 0.38 + 1.7),
            0.34 * math.sin(t_sec * 3.65 + ph * math.tau * 0.44 + 2.9),
        )

    def _draw_particles(
        self,
        painter: QPainter,
        wf: float,
        hf: float,
        ph: float,
        t_sec: float,
        scale: float,
        motion_boost: float,
    ) -> None:
        painter.save()
        n = 26 + int(14 * motion_boost)
        for i in range(n):
            seed = i * 17.913 + ph * 40.0
            px = (math.sin(seed * 1.1) * 0.5 + 0.5) * wf * 0.92 + wf * 0.04
            drift = t_sec * (8.0 + (i % 5) * 2.0) + ph * 30.0
            py = ((math.cos(seed * 0.7) * 0.5 + 0.5) * hf * 0.72 + drift * 0.35) % (hf * 0.88)
            tw = 0.5 + 0.5 * math.sin(t_sec * 2.2 + i * 0.4)
            r = (1.05 + (i % 3) * 0.42 + motion_boost * 0.55) * scale
            a = int(16 + 38 * tw + 22 * motion_boost)
            if i % 4 == 0:
                c = QColor(255, 220, 120, min(255, a))
            elif i % 4 == 1:
                c = QColor(180, 210, 255, min(255, a - 4))
            else:
                c = QColor(255, 255, 255, min(255, a - 10))
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(c)
            painter.drawEllipse(QRectF(px - r, py - r, r * 2, r * 2))
            # Traînées courtes pendant les phases rapides
            if motion_boost > 0.35 and i % 5 == 0:
                painter.setPen(QPen(c, max(0.6, 1.1 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                streak = (6.0 + motion_boost * 10.0) * scale
                ang_s = seed * 2.1 + t_sec * 1.7
                painter.drawLine(
                    QPointF(px, py),
                    QPointF(px + math.cos(ang_s) * streak, py + math.sin(ang_s) * streak * 0.55),
                )
        painter.restore()

    def _draw_impact_rings(
        self,
        painter: QPainter,
        x: float,
        y: float,
        scale: float,
        strength: float,
    ) -> None:
        if strength < 0.04:
            return
        painter.save()
        for k in range(3):
            t = k / 3.0
            rad = (10.0 + t * 28.0) * scale * (0.55 + 0.45 * strength)
            a = int(55 * strength * strength * (1.0 - t * 0.5))
            painter.setPen(QPen(QColor(255, 230, 160, a), max(0.85, 1.15 * scale)))
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawEllipse(QRectF(x - rad, y - rad, rad * 2, rad * 2))
        painter.restore()

    def _draw_tcp_spark(
        self,
        painter: QPainter,
        x: float,
        y: float,
        scale: float,
        strength: float,
    ) -> None:
        if strength < 0.12:
            return
        painter.save()
        n_ray = 10
        for i in range(n_ray):
            ang = (i / n_ray) * math.tau + strength * 1.7
            r0 = 4.0 * scale
            r1 = (14.0 + 10.0 * strength) * scale
            a = int(120 * strength * strength)
            painter.setPen(
                QPen(QColor(255, 248, 220, a), max(0.65, 1.0 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            )
            painter.drawLine(
                QPointF(x + math.cos(ang) * r0, y + math.sin(ang) * r0),
                QPointF(x + math.cos(ang) * r1, y + math.sin(ang) * r1),
            )
        painter.restore()

    def _draw_station_captions(
        self,
        painter: QPainter,
        cx: float,
        cy: float,
        scale: float,
        pick_a: float,
        place_a: float,
    ) -> None:
        painter.save()
        font = QFont()
        font.setFamilies(["Inter", "Segoe UI", "Helvetica Neue", "Arial", "sans-serif"])
        font.setPixelSize(max(8, int(9 * scale)))
        font.setWeight(QFont.Weight.DemiBold)
        painter.setFont(font)
        fm = QFontMetricsF(font)
        for label, lx, ly, alpha in (
            ("PICK", cx - 62 * scale - fm.horizontalAdvance("PICK") * 0.5, cy + 52 * scale, pick_a),
            ("PLACE", cx + 58 * scale - fm.horizontalAdvance("PLACE") * 0.5, cy + 48 * scale, place_a),
        ):
            if alpha < 0.08:
                continue
            a = int(55 + 120 * alpha)
            painter.setPen(QColor(255, 255, 255, min(200, a)))
            painter.drawText(QPointF(lx, ly), label)
        painter.restore()

    def _draw_hud_corners(self, painter: QPainter, wf: float, hf: float, ph: float, scale: float) -> None:
        painter.save()
        L = max(18.0, 26.0 * scale)
        m = 10.0 * scale
        flicker = int(38 + 28 * math.sin(ph * math.tau * 2.0))
        pen = QPen(QColor(255, 210, 90, flicker), max(1.0, 1.4 * scale))
        painter.setPen(pen)
        painter.drawLine(QPointF(m, m), QPointF(m + L, m))
        painter.drawLine(QPointF(m, m), QPointF(m, m + L))
        painter.drawLine(QPointF(wf - m, m), QPointF(wf - m - L, m))
        painter.drawLine(QPointF(wf - m, m), QPointF(wf - m, m + L))
        painter.drawLine(QPointF(m, hf - m), QPointF(m + L, hf - m))
        painter.drawLine(QPointF(m, hf - m), QPointF(m, hf - m - L))
        painter.drawLine(QPointF(wf - m, hf - m), QPointF(wf - m - L, hf - m))
        painter.drawLine(QPointF(wf - m, hf - m), QPointF(wf - m, hf - m - L))
        painter.restore()

    def _draw_shimmer_sweep(self, painter: QPainter, wf: float, hf: float, ph: float) -> None:
        painter.save()
        painter.setCompositionMode(QPainter.CompositionMode.CompositionMode_Screen)
        x0 = ph * (wf + 120.0) - 60.0
        grad = QLinearGradient(x0, 0.0, x0 + 100.0, hf)
        grad.setColorAt(0.0, QColor(255, 255, 255, 0))
        grad.setColorAt(0.45, QColor(200, 230, 255, 22))
        grad.setColorAt(0.55, QColor(255, 245, 200, 28))
        grad.setColorAt(1.0, QColor(255, 255, 255, 0))
        painter.fillRect(QRectF(0, 0, wf, hf), grad)
        painter.restore()

    def _draw_wordmark(
        self, painter: QPainter, w: float, h: float, scale: float, t_sec: float, ph: float
    ) -> None:
        y = h - 8 * scale
        font = QFont()
        font.setFamilies(["Inter", "Segoe UI", "Helvetica Neue", "Arial", "sans-serif"])
        font.setPixelSize(max(18, int(26 * scale)))
        font.setWeight(QFont.Weight.Black)
        painter.setFont(font)
        fm = QFontMetricsF(font)
        text = "DEXIA"
        base_cols = [
            QColor(110, 143, 230),
            QColor(110, 143, 230),
            QColor(255, 212, 42),
            QColor(110, 143, 230),
            QColor(110, 143, 230),
        ]
        total_w = fm.horizontalAdvance(text)
        x0 = w * 0.5 - total_w * 0.5
        for ox, oy, alpha in ((0, 2, 55), (-1, 3, 35), (2, 1, 42), (1, 2, 28)):
            painter.setPen(QColor(255, 200, 60, alpha))
            xi = x0 + ox
            for ch in text:
                painter.drawText(QPointF(xi, y + oy), ch)
                xi += fm.horizontalAdvance(ch)
        shift = (t_sec * 90.0 + ph * 40.0) % (total_w + 80.0)
        x = x0
        for i, ch in enumerate(text):
            adv = fm.horizontalAdvance(ch)
            rect = QRectF(x, y - fm.ascent(), adv, fm.height())
            g = QLinearGradient(rect.left() - shift, 0.0, rect.right() - shift + 50.0, 0.0)
            bc = base_cols[i]
            g.setColorAt(0.0, bc)
            g.setColorAt(0.42, bc.lighter(118))
            g.setColorAt(0.5, QColor(255, 255, 255, 230))
            g.setColorAt(0.58, bc.lighter(115))
            g.setColorAt(1.0, bc)
            painter.setPen(QPen(QBrush(g), 1.0))
            painter.drawText(QPointF(x, y), ch)
            x += adv

    def _gripper_geometry(
        self, x5: float, y5: float, x6: float, y6: float, grip: float, scale: float
    ) -> tuple[
        float,
        float,
        float,
        float,
        float,
        float,
        tuple[float, float],
        tuple[float, float],
        tuple[float, float],
        tuple[float, float],
        tuple[float, float],
        tuple[float, float],
    ]:
        """Retourne vx,vy, perp, et points bl, br, fl, fr, p1L, p1R pour corps + doigts."""
        gdx, gdy = x6 - x5, y6 - y5
        glen = math.hypot(gdx, gdy) or 1.0
        vx, vy = gdx / glen, gdy / glen
        perp_x, perp_y = -vy, vx

        Bx = x5 + vx * 3.35 * scale
        By = y5 + vy * 3.35 * scale
        Fx = x5 + vx * 12.6 * scale
        Fy = y5 + vy * 12.6 * scale
        w_back = 4.0 * scale
        w_front = (5.4 + 0.45 * (1.0 - grip) + 0.15 * grip) * scale

        bl = (Bx + perp_x * w_back, By + perp_y * w_back)
        br = (Bx - perp_x * w_back, By - perp_y * w_back)
        fl = (Fx + perp_x * w_front, Fy + perp_y * w_front)
        fr = (Fx - perp_x * w_front, Fy - perp_y * w_front)

        g_eff = grip * grip * (3.0 - 2.0 * grip)
        spread = math.radians(2.5 + (1.0 - g_eff) * 31.5)
        c_sp, s_sp = math.cos(spread), math.sin(spread)
        dir_lx = vx * c_sp - perp_x * s_sp
        dir_ly = vy * c_sp - perp_y * s_sp
        dir_rx = vx * c_sp + perp_x * s_sp
        dir_ry = vy * c_sp + perp_y * s_sp
        finger_len = (14.0 + 1.35 * g_eff) * scale
        p1L = (fl[0] + dir_lx * finger_len, fl[1] + dir_ly * finger_len)
        p1R = (fr[0] + dir_rx * finger_len, fr[1] + dir_ry * finger_len)

        return vx, vy, perp_x, perp_y, Bx, By, bl, br, fl, fr, p1L, p1R

    def _draw_gripper_body(
        self,
        painter: QPainter,
        x5: float,
        y5: float,
        x6: float,
        y6: float,
        grip: float,
        scale: float,
    ) -> None:
        """Bride + boîtier de pince (sous la pièce)."""
        vx, vy, perp_x, perp_y, Bx, By, bl, br, fl, fr, _p1L, _p1R = self._gripper_geometry(
            x5, y5, x6, y6, grip, scale
        )
        del _p1L, _p1R

        # Manchon d’attache (anneau)
        painter.setPen(Qt.PenStyle.NoPen)
        rg = QRadialGradient(x5, y5, 5.5 * scale)
        rg.setColorAt(0.0, QColor(110, 125, 165, 210))
        rg.setColorAt(0.55, QColor(55, 62, 88, 230))
        rg.setColorAt(1.0, QColor(40, 46, 64, 120))
        painter.setBrush(QBrush(rg))
        painter.drawEllipse(QRectF(x5 - 4.8 * scale, y5 - 4.8 * scale, 9.6 * scale, 9.6 * scale))
        painter.setPen(QPen(QColor(255, 255, 255, 100), max(0.75, 0.9 * scale)))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QRectF(x5 - 3.5 * scale, y5 - 3.5 * scale, 7.0 * scale, 7.0 * scale))

        # Collier / axe d’entrée
        mid_bx = (x5 + Bx) * 0.5
        mid_by = (y5 + By) * 0.5
        painter.setPen(QPen(QColor(35, 42, 62), max(7.0, 8.5 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(QPointF(x5, y5), QPointF(mid_bx, mid_by))
        painter.setPen(QPen(QColor(95, 108, 145), max(4.5, 5.2 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(QPointF(x5, y5), QPointF(mid_bx, mid_by))

        # Bride étroite + coins arrondis (évite le « carré » bleu derrière le boîtier)
        mh = 4.2 * scale
        m0l = (x5 + perp_x * mh, y5 + perp_y * mh)
        m0r = (x5 - perp_x * mh, y5 - perp_y * mh)
        join_l = (Bx + vx * (-0.8 * scale) + perp_x * 4.0 * scale, By + vy * (-0.8 * scale) + perp_y * 4.0 * scale)
        join_r = (Bx + vx * (-0.8 * scale) - perp_x * 4.0 * scale, By + vy * (-0.8 * scale) - perp_y * 4.0 * scale)
        flange = QPainterPath()
        flange.moveTo(QPointF(*m0l))
        flange.lineTo(QPointF(*m0r))
        flange.lineTo(QPointF(*join_r))
        flange.lineTo(QPointF(*join_l))
        flange.closeSubpath()
        fg = QLinearGradient(QPointF(x5, y5), QPointF(Bx, By))
        fg.setColorAt(0.0, QColor(52, 60, 85, 185))
        fg.setColorAt(1.0, QColor(42, 48, 68, 155))
        painter.setPen(QPen(QColor(90, 98, 125, 130), max(0.85, 0.95 * scale)))
        painter.setBrush(QBrush(fg))
        painter.drawPath(flange)

        body = QPainterPath()
        body.moveTo(QPointF(*bl))
        body.lineTo(QPointF(*fl))
        body.lineTo(QPointF(*fr))
        body.lineTo(QPointF(*br))
        body.closeSubpath()
        mx, my = (fl[0] + fr[0]) * 0.5, (fl[1] + fr[1]) * 0.5
        lg = QLinearGradient(QPointF(Bx, By), QPointF(mx, my))
        lg.setColorAt(0.0, QColor(42, 50, 75))
        lg.setColorAt(0.35, QColor(72, 82, 118))
        lg.setColorAt(0.72, QColor(92, 102, 138))
        lg.setColorAt(1.0, QColor(34, 40, 58))
        painter.setPen(QPen(QColor(255, 255, 255, 100), max(1.05, 1.2 * scale)))
        painter.setBrush(QBrush(lg))
        painter.drawPath(body)
        painter.setPen(QPen(QColor(0, 0, 0, 55), max(0.85, 1.0 * scale)))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPath(body)

        # Arêtes latérales + chanfrein lumineux
        painter.setPen(QPen(QColor(255, 255, 255, 38), max(0.65, 0.8 * scale)))
        painter.drawLine(QPointF(*bl), QPointF(*fl))
        painter.drawLine(QPointF(*br), QPointF(*fr))
        hl_a = _mix(bl[0], fl[0], 0.35)
        hl_ay = _mix(bl[1], fl[1], 0.35)
        hl_b = _mix(br[0], fr[0], 0.35)
        hl_by = _mix(br[1], fr[1], 0.35)
        painter.setPen(QPen(QColor(255, 255, 255, 72), max(0.9, 1.05 * scale)))
        painter.drawLine(QPointF(hl_a, hl_ay), QPointF(hl_b, hl_by))

        # Rainure centrale (prise doigts)
        gc_x = (fl[0] + fr[0]) * 0.5 + vx * 1.2 * scale
        gc_y = (fl[1] + fr[1]) * 0.5 + vy * 1.2 * scale
        g0 = (gc_x - vx * 2.8 * scale, gc_y - vy * 2.8 * scale)
        g1 = (gc_x + vx * 3.2 * scale, gc_y + vy * 3.2 * scale)
        painter.setPen(QPen(QColor(12, 16, 28, 160), max(1.2, 1.35 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(QPointF(*g0), QPointF(*g1))

        scx = (Bx + mx) * 0.5 + vx * 1.8 * scale
        scy = (By + my) * 0.5 + vy * 1.8 * scale
        painter.setPen(QPen(QColor(30, 34, 48), max(0.9, 1.0 * scale)))
        painter.setBrush(QColor(70, 78, 98))
        sr = 1.85 * scale
        painter.drawEllipse(QRectF(scx - sr, scy - sr, sr * 2, sr * 2))
        painter.setPen(QPen(QColor(255, 255, 255, 90), 0.65 * scale))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QRectF(scx - sr * 0.45, scy - sr * 0.45, sr * 0.9, sr * 0.9))

    def _draw_gripper_fingers(
        self,
        painter: QPainter,
        x5: float,
        y5: float,
        x6: float,
        y6: float,
        grip: float,
        scale: float,
    ) -> None:
        """Doigts, pads, rotules, halo TCP."""
        vx, vy, perp_x, perp_y, _Bx, _By, _bl, _br, fl, fr, p1L, p1R = self._gripper_geometry(
            x5, y5, x6, y6, grip, scale
        )
        del _Bx, _By, _bl, _br

        painter.setPen(QPen(QColor(255, 200, 70, 45), max(9.0, 10.5 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawLine(QPointF(*fl), QPointF(*p1L))
        painter.drawLine(QPointF(*fr), QPointF(*p1R))

        painter.setPen(QPen(QColor(165, 180, 215, 120), max(4.2, 4.8 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(QPointF(*fl), QPointF(*p1L))
        painter.drawLine(QPointF(*fr), QPointF(*p1R))

        painter.setPen(QPen(QColor(218, 226, 248), max(2.8, 3.4 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(QPointF(*fl), QPointF(*p1L))
        painter.drawLine(QPointF(*fr), QPointF(*p1R))

        # Âme rigide (ligne sombre centrale)
        painter.setPen(QPen(QColor(55, 62, 88, 200), max(1.05, 1.2 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        for fa, fb in ((fl, p1L), (fr, p1R)):
            mxs = fa[0] + (fb[0] - fa[0]) * 0.5
            mys = fa[1] + (fb[1] - fa[1]) * 0.5
            painter.drawLine(QPointF(fa[0], fa[1]), QPointF(mxs, mys))

        pad_in = 2.05 * scale
        painter.setPen(QPen(QColor(255, 200, 95, 210), max(1.6, 2.0 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(
            QPointF(fl[0] - perp_x * pad_in, fl[1] - perp_y * pad_in),
            QPointF(p1L[0] - perp_x * pad_in, p1L[1] - perp_y * pad_in),
        )
        painter.drawLine(
            QPointF(fr[0] + perp_x * pad_in, fr[1] + perp_y * pad_in),
            QPointF(p1R[0] + perp_x * pad_in, p1R[1] + perp_y * pad_in),
        )
        # Bandes antidérapantes sur pads
        for fa, fb, sgn in ((fl, p1L, -1.0), (fr, p1R, 1.0)):
            for frac in (0.35, 0.55, 0.72):
                px_ = fa[0] + (fb[0] - fa[0]) * frac + sgn * perp_x * (pad_in + 0.55 * scale)
                py_ = fa[1] + (fb[1] - fa[1]) * frac + sgn * perp_y * (pad_in + 0.55 * scale)
                dx_ = (fb[0] - fa[0]) * 0.06
                dy_ = (fb[1] - fa[1]) * 0.06
                painter.setPen(QPen(QColor(80, 55, 30, 140), max(0.55, 0.65 * scale), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                painter.drawLine(QPointF(px_ - dx_, py_ - dy_), QPointF(px_ + dx_, py_ + dy_))

        for kx, ky in (fl, fr):
            painter.setBrush(QColor(255, 214, 70))
            painter.setPen(QPen(QColor(255, 255, 255, 140), 0.9 * scale))
            kr = 2.1 * scale
            painter.drawEllipse(QRectF(kx - kr, ky - kr, kr * 2, kr * 2))

        # Noeuds intermédiaires + embouts souples
        for fa, fb in ((fl, p1L), (fr, p1R)):
            mxk = fa[0] + (fb[0] - fa[0]) * 0.5
            myk = fa[1] + (fb[1] - fa[1]) * 0.5
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(255, 220, 100, 35))
            painter.drawEllipse(QRectF(mxk - 3.8 * scale, myk - 3.8 * scale, 7.6 * scale, 7.6 * scale))
            painter.setBrush(QColor(235, 240, 255))
            painter.setPen(QPen(QColor(180, 195, 230), 0.85 * scale))
            k2 = 1.45 * scale
            painter.drawEllipse(QRectF(mxk - k2, myk - k2, k2 * 2, k2 * 2))

            tip_g = QRadialGradient(fb[0], fb[1], 4.5 * scale)
            tip_g.setColorAt(0.0, QColor(250, 255, 255, 235))
            tip_g.setColorAt(0.55, QColor(190, 200, 230, 200))
            tip_g.setColorAt(1.0, QColor(120, 130, 170, 90))
            painter.setBrush(QBrush(tip_g))
            painter.setPen(QPen(QColor(255, 255, 255, 130), 0.75 * scale))
            tr = 2.65 * scale
            painter.drawEllipse(QRectF(fb[0] - tr, fb[1] - tr, tr * 2, tr * 2))

        tcp_x = (p1L[0] + p1R[0]) * 0.5 + vx * 2.55 * scale
        tcp_y = (p1L[1] + p1R[1]) * 0.5 + vy * 2.55 * scale
        painter.setPen(Qt.PenStyle.NoPen)
        g_tcp = QRadialGradient(tcp_x, tcp_y, 6.2 * scale)
        g_tcp.setColorAt(0.0, QColor(255, 248, 200, 215))
        g_tcp.setColorAt(0.45, QColor(255, 210, 100, 90))
        g_tcp.setColorAt(1.0, QColor(255, 200, 80, 0))
        painter.setBrush(g_tcp)
        painter.drawEllipse(QRectF(tcp_x - 4.5 * scale, tcp_y - 4.5 * scale, 9 * scale, 9 * scale))

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        w, h = max(1, self.width()), max(1, self.height())
        wf, hf = float(w), float(h)
        t_sec = self._elapsed.elapsed() / 1000.0
        ph = self._phase()
        breathe = 0.55 + 0.45 * math.sin(ph * math.tau * 0.5)

        # Pivot plus bas + échelle réduite : le bras tient dans le cadre même presque vertical.
        cx, cy = wf * 0.5, hf * 0.635
        scale = min(wf, hf) / 318.0
        link_mul = 0.93

        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

        # Fond : double halo (fixe + orbite lente)
        ox = 22.0 * math.sin(t_sec * 0.7)
        oy = 16.0 * math.cos(t_sec * 0.55)
        vig = QRadialGradient(cx + ox, cy - 15 * scale + oy, max(wf, hf) * 0.72)
        vig.setColorAt(0.0, QColor(255, 220, 90, int(24 + 20 * breathe)))
        vig.setColorAt(0.35, QColor(55, 78, 140, 38))
        vig.setColorAt(0.75, QColor(18, 22, 45, 14))
        vig.setColorAt(1.0, QColor(8, 10, 22, 0))
        painter.fillRect(self.rect(), vig)
        sec = QRadialGradient(cx - 40 * scale, cy + 20 * scale, min(wf, hf) * 0.4)
        sec.setColorAt(0.0, QColor(100, 150, 255, int(12 + 10 * math.sin(t_sec * 1.8))))
        sec.setColorAt(1.0, QColor(100, 150, 255, 0))
        painter.fillRect(self.rect(), sec)

        motion_boost = 0.0
        if 0.48 <= ph <= 0.72:
            motion_boost = math.sin((ph - 0.48) / 0.24 * math.pi)
        motion_boost = max(
            motion_boost,
            0.62
            * _smoothstep(0.36, 0.44, ph)
            * (1.0 - _smoothstep(0.48, 0.56, ph)),
        )
        # Descentes pick / place : léger boost traînées
        motion_boost = max(
            motion_boost,
            0.52 * _smoothstep(0.26, 0.38, ph) * (1.0 - _smoothstep(0.44, 0.53, ph)),
        )
        motion_boost = max(
            motion_boost,
            0.48 * _smoothstep(0.66, 0.75, ph) * (1.0 - _smoothstep(0.78, 0.86, ph)),
        )
        motion_boost = max(motion_boost, 0.35 * _smoothstep(0.06, 0.18, ph) * (1.0 - _smoothstep(0.20, 0.28, ph)))

        self._draw_particles(painter, wf, hf, ph, t_sec, scale, motion_boost)

        # Grille avec dérive
        painter.setPen(QPen(QColor(255, 255, 255, 11), 1.0))
        step = max(22.0, 28.0 * scale)
        drift = (ph * step * 0.35) % step
        gx = drift
        gy = (hf * 0.28 + t_sec * 3.0) % step
        x_ = gx
        while x_ < wf:
            painter.drawLine(QPointF(x_, 0), QPointF(x_, hf))
            x_ += step
        y_ = gy
        while y_ < hf:
            painter.drawLine(QPointF(0, y_), QPointF(wf, y_))
            y_ += step

        base_deg, sh_deg, el_deg, wr1_deg, wr2_deg, wr3_deg, grip, block_a = self._pose(ph, t_sec)
        m1, m2, m3, m4, m5, m6 = self._axis_micro_oscillation(t_sec, ph)
        base_deg += m1
        sh_deg += m2
        el_deg += m3
        wr1_deg += m4
        wr2_deg += m5
        wr3_deg += m6
        base_deg, sh_deg, el_deg, wr1_deg, wr2_deg, wr3_deg = _clamp_splash_chain(
            base_deg, sh_deg, el_deg, wr1_deg, wr2_deg, wr3_deg
        )
        base_deg, sh_deg, el_deg, wr1_deg, wr2_deg, wr3_deg = self._filter_arm_axes(
            base_deg, sh_deg, el_deg, wr1_deg, wr2_deg, wr3_deg
        )
        grip = max(0.0, min(1.0, grip + 0.038 * math.sin(t_sec * 4.12 + ph * math.tau * 0.47)))

        ph_g = (ph - 0.024 + 1.0) % 1.0
        bg, sg, eg, w1g, w2g, w3g, gg, _ = self._pose(ph_g, t_sec)
        gm1, gm2, gm3, gm4, gm5, gm6 = self._axis_micro_oscillation(t_sec, ph_g)
        bg += gm1
        sg += gm2
        eg += gm3
        w1g += gm4
        w2g += gm5
        w3g += gm6
        bg, sg, eg, w1g, w2g, w3g = _clamp_splash_chain(bg, sg, eg, w1g, w2g, w3g)

        points, x5, y5, x6, y6 = _fk_arm_points(
            cx,
            cy,
            scale,
            link_mul,
            base_deg,
            sh_deg,
            el_deg,
            wr1_deg,
            wr2_deg,
            wr3_deg,
            grip,
        )
        points_g, _, _, _, _ = _fk_arm_points(
            cx, cy, scale, link_mul, bg, sg, eg, w1g, w2g, w3g, gg
        )

        # Fils d’aplomb (derrière le bras) : montre la descente verticale vers pick / place
        drop_pk = _smoothstep(0.26, 0.38, ph) * (1.0 - _smoothstep(0.44, 0.53, ph))
        drop_pl = _smoothstep(0.66, 0.75, ph) * (1.0 - _smoothstep(0.78, 0.86, ph))
        if drop_pk > 0.06:
            painter.save()
            painter.setPen(
                QPen(
                    QColor(255, 210, 120, int(28 + 70 * drop_pk)),
                    max(0.75, 1.0 * scale),
                    Qt.PenStyle.DotLine,
                )
            )
            painter.drawLine(QPointF(x6, y6), QPointF(x6, cy + 24 * scale))
            painter.restore()
        if drop_pl > 0.06:
            painter.save()
            painter.setPen(
                QPen(
                    QColor(150, 205, 255, int(26 + 62 * drop_pl)),
                    max(0.75, 1.0 * scale),
                    Qt.PenStyle.DotLine,
                )
            )
            painter.drawLine(QPointF(x6, y6), QPointF(x6, cy + 22 * scale))
            painter.restore()

        ring_pulse = 0.55 + 0.45 * math.sin(ph * math.tau * 1.7)
        # Renforce visuellement la station active pendant pick / place
        pick_boost = 1.0
        if 0.20 <= ph <= 0.50:
            pick_boost = 1.0 + 0.42 * math.sin((ph - 0.20) / 0.30 * math.pi)
        place_boost = 1.0
        if 0.58 <= ph <= 0.84:
            place_boost = 1.0 + 0.38 * math.sin((ph - 0.58) / 0.26 * math.pi)

        # Zones pick (ambre, gauche) / place (bleu, droite) + anneaux
        painter.setPen(Qt.PenStyle.NoPen)
        z_pick = QRadialGradient(cx - 62 * scale, cy + 38 * scale, 48 * scale)
        z_pick.setColorAt(
            0.0,
            QColor(255, 200, 60, int((26 + 18 * ring_pulse) * pick_boost)),
        )
        z_pick.setColorAt(1.0, QColor(255, 200, 60, 0))
        painter.setBrush(z_pick)
        painter.drawEllipse(QRectF(cx - 118 * scale, cy + 8 * scale, 112 * scale, 36 * scale))
        painter.setPen(
            QPen(
                QColor(255, 200, 80, int((35 + 40 * ring_pulse) * pick_boost)),
                1.2 * scale,
            )
        )
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QRectF(cx - 118 * scale, cy + 8 * scale, 112 * scale, 36 * scale))

        z_place = QRadialGradient(cx + 58 * scale, cy + 34 * scale, 44 * scale)
        z_place.setColorAt(
            0.0,
            QColor(100, 160, 255, int((20 + 14 * ring_pulse) * place_boost)),
        )
        z_place.setColorAt(1.0, QColor(100, 160, 255, 0))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(z_place)
        painter.drawEllipse(QRectF(cx + 8 * scale, cy + 6 * scale, 104 * scale, 32 * scale))
        painter.setPen(
            QPen(
                QColor(120, 190, 255, int((28 + 35 * ring_pulse) * place_boost)),
                1.0 * scale,
            )
        )
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QRectF(cx + 8 * scale, cy + 6 * scale, 104 * scale, 32 * scale))

        cap_pick = _smoothstep(0.18, 0.28, ph) * (1.0 - _smoothstep(0.48, 0.62, ph))
        cap_place = _smoothstep(0.58, 0.68, ph) * (1.0 - _smoothstep(0.88, 0.96, ph))
        self._draw_station_captions(painter, cx, cy, scale, cap_pick, cap_place)

        # Traînée cinétique (léger fantôme décalé en phase)
        painter.save()
        painter.setOpacity(0.11 + 0.12 * motion_boost)
        gh = QPainterPath()
        gh.moveTo(QPointF(*points_g[0]))
        for pt in points_g[1:]:
            gh.lineTo(QPointF(*pt))
        painter.setPen(
            QPen(QColor(130, 200, 255, 85), 18 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
        )
        painter.drawPath(gh)
        painter.setPen(
            QPen(QColor(255, 210, 120, 55), 10 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
        )
        painter.drawPath(gh)
        painter.restore()

        grasp_shock = _smoothstep(0.38, 0.44, ph) * (1.0 - _smoothstep(0.46, 0.53, ph))
        place_shock = _smoothstep(0.72, 0.78, ph) * (1.0 - _smoothstep(0.80, 0.86, ph))
        self._draw_impact_rings(painter, cx - 62 * scale, cy + 26 * scale, scale, grasp_shock)
        self._draw_impact_rings(painter, cx + 60 * scale, cy + 22 * scale, scale, place_shock)
        self._draw_tcp_spark(painter, x6, y6, scale, grasp_shock * 0.95)

        # Base
        painter.setPen(QPen(QColor(255, 255, 255, 45), 1.2 * scale))
        painter.setBrush(QColor(28, 38, 68))
        painter.drawEllipse(QRectF(cx - 24 * scale, cy - 8 * scale, 48 * scale, 20 * scale))
        painter.setBrush(QColor(40, 52, 92))
        painter.drawEllipse(QRectF(cx - 18 * scale, cy - 11 * scale, 36 * scale, 16 * scale))

        # Reflet au sol (miroir + écrasement)
        fy = hf * 0.74

        def refl_pt(px: float, py: float) -> tuple[float, float]:
            return px, fy + (fy - py) * 0.24

        painter.save()
        painter.setOpacity(0.14)
        rpts = [refl_pt(*pt) for pt in points]
        painter.setPen(QPen(QColor(160, 190, 255), 4.5 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        for i in range(len(rpts) - 1):
            painter.drawLine(QPointF(*rpts[i]), QPointF(*rpts[i + 1]))
        painter.setOpacity(0.08)
        painter.setPen(QPen(QColor(255, 220, 120), 12 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        for i in range(len(rpts) - 1):
            painter.drawLine(QPointF(*rpts[i]), QPointF(*rpts[i + 1]))
        painter.restore()

        # Bloom silhouette
        painter.save()
        path = QPainterPath()
        path.moveTo(QPointF(*points[0]))
        for pt in points[1:]:
            path.lineTo(QPointF(*pt))
        painter.setPen(QPen(QColor(255, 210, 80, 40), 24 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPath(path)
        painter.restore()

        def draw_segment(ax: float, ay: float, bx: float, by: float) -> None:
            painter.setPen(QPen(QColor(0, 0, 0, 72), 12 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawLine(QPointF(ax + 2.5 * scale, ay + 3 * scale), QPointF(bx + 2.5 * scale, by + 3 * scale))
            painter.setPen(QPen(QColor(255, 200, 50, 52), 17 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawLine(QPointF(ax, ay), QPointF(bx, by))
            painter.setPen(QPen(QColor(180, 200, 255, 95), 9 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawLine(QPointF(ax, ay), QPointF(bx, by))
            painter.setPen(QPen(QColor(245, 248, 255), 5.5 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawLine(QPointF(ax, ay), QPointF(bx, by))
            painter.setPen(QPen(QColor(255, 255, 255, 210), 1.4 * scale, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            mx, my = (ax + bx) * 0.5, (ay + by) * 0.5
            painter.drawLine(QPointF(ax * 0.55 + mx * 0.45, ay * 0.55 + my * 0.45), QPointF(bx * 0.55 + mx * 0.45, by * 0.55 + my * 0.45))

        for i in range(len(points) - 1):
            draw_segment(*points[i], *points[i + 1])

        joint_r = 6 * scale
        pulse = 0.65 + 0.35 * math.sin(ph * math.tau * 1.3)
        j_pulse = grasp_shock * 95 + place_shock * 75
        for ji, (jx, jy) in enumerate(points[:6]):
            ring_a = int(55 + 100 * pulse * (0.4 + 0.15 * ji) + j_pulse * (0.45 + 0.12 * ji))
            painter.setPen(Qt.PenStyle.NoPen)
            gr = QRadialGradient(jx, jy, joint_r * 3.0)
            gr.setColorAt(0.0, QColor(255, 235, 120, min(130, ring_a + 15)))
            gr.setColorAt(0.55, QColor(255, 180, 40, 40))
            gr.setColorAt(1.0, QColor(255, 180, 40, 0))
            painter.setBrush(gr)
            painter.drawEllipse(QRectF(jx - joint_r * 2.2, jy - joint_r * 2.2, joint_r * 4.4, joint_r * 4.4))
            painter.setBrush(QColor(255, 214, 55))
            painter.setPen(QPen(QColor(255, 255, 255, 170), 1.1 * scale))
            painter.drawEllipse(QRectF(jx - joint_r, jy - joint_r, joint_r * 2, joint_r * 2))

        self._draw_gripper_body(painter, x5, y5, x6, y6, grip, scale)

        if block_a > 0.04:
            gdx, gdy = x6 - x5, y6 - y5
            glen = math.hypot(gdx, gdy) or 1.0
            t_vx, t_vy = gdx / glen, gdy / glen
            bx = _mix(x5, x6, 0.56)
            by = _mix(y5, y6, 0.56)
            painter.setOpacity(block_a)
            painter.save()
            painter.translate(QPointF(bx, by))
            painter.rotate(math.degrees(math.atan2(t_vy, t_vx)) + 90.0)
            box = QPainterPath()
            bw, bh = 14.0 * scale, 18.5 * scale
            br = QRectF(-bw * 0.5, -bh * 0.5, bw, bh)
            box.addRoundedRect(br, 4.0 * scale, 4.0 * scale)
            lg = QLinearGradient(br.topLeft(), br.bottomRight())
            lg.setColorAt(0.0, QColor(130, 165, 255))
            lg.setColorAt(0.45, QColor(70, 95, 200))
            lg.setColorAt(1.0, QColor(45, 60, 140))
            painter.fillPath(box, lg)
            painter.strokePath(box, QPen(QColor(255, 255, 255, 150), 1.3 * scale))
            shine_path = QPainterPath()
            shine_path.addRoundedRect(
                QRectF(br.left(), br.top(), br.width(), br.height() * 0.38),
                3.0 * scale,
                3.0 * scale,
            )
            shine = QLinearGradient(br.left(), br.top(), br.left(), br.top() + br.height() * 0.38)
            shine.setColorAt(0.0, QColor(255, 255, 255, 0))
            shine.setColorAt(0.5, QColor(255, 255, 255, 90))
            shine.setColorAt(1.0, QColor(255, 255, 255, 0))
            painter.fillPath(shine_path, QBrush(shine))
            painter.restore()
            painter.setOpacity(1.0)

        self._draw_gripper_fingers(painter, x5, y5, x6, y6, grip, scale)

        self._draw_shimmer_sweep(painter, wf, hf, ph)
        painter.save()
        painter.setOpacity(0.48)
        self._draw_shimmer_sweep(painter, wf, hf, (ph * 0.62 + 0.37) % 1.0)
        painter.restore()
        self._draw_hud_corners(painter, wf, hf, ph, scale)

        floor = QLinearGradient(0, hf * 0.82, 0, hf)
        floor.setColorAt(0.0, QColor(255, 255, 255, 0))
        floor.setColorAt(1.0, QColor(0, 0, 0, 48))
        painter.fillRect(self.rect(), floor)

        self._draw_wordmark(painter, wf, hf, scale, t_sec, ph)
