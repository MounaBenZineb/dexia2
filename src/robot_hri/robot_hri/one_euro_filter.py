"""1-Euro filter (Casiez et al., 2012) — adaptive low-latency smoothing for noisy signals."""

from __future__ import annotations

import math
from typing import Optional


def _alpha(cutoff: float, dt: float) -> float:
    if dt <= 0.0:
        return 1.0
    tau = 1.0 / (2.0 * math.pi * cutoff)
    return 1.0 / (1.0 + tau / dt)


class OneEuroFilter:
    """Smooths a scalar stream; low cutoff at rest, follows fast motion via ``beta``."""

    def __init__(
        self,
        *,
        freq: float = 30.0,
        min_cutoff: float = 1.0,
        beta: float = 0.007,
        d_cutoff: float = 1.0,
    ) -> None:
        self.freq = max(1e-3, float(freq))
        self.min_cutoff = max(1e-6, float(min_cutoff))
        self.beta = max(0.0, float(beta))
        self.d_cutoff = max(1e-6, float(d_cutoff))
        self._x_prev: Optional[float] = None
        self._dx_prev = 0.0
        self._t_prev: Optional[float] = None

    def reset(self) -> None:
        self._x_prev = None
        self._dx_prev = 0.0
        self._t_prev = None

    def __call__(self, x: float, t: Optional[float] = None) -> float:
        if t is None:
            t = self._t_prev + 1.0 / self.freq if self._t_prev is not None else 0.0
        if self._t_prev is None:
            self._t_prev = t
            self._x_prev = x
            return float(x)
        dt = max(1e-6, float(t) - float(self._t_prev))
        self._t_prev = t

        dx = (x - float(self._x_prev)) / dt if self._x_prev is not None else 0.0
        edx = _alpha(self.d_cutoff, dt) * dx + (1.0 - _alpha(self.d_cutoff, dt)) * self._dx_prev
        self._dx_prev = edx

        cutoff = self.min_cutoff + self.beta * abs(edx)
        a = _alpha(cutoff, dt)
        xf = a * x + (1.0 - a) * float(self._x_prev)
        self._x_prev = xf
        return float(xf)
