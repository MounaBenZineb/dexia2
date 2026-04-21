"""Lecture de STL binaire (sans dépendance lourde)."""

from __future__ import annotations

import struct
from pathlib import Path

import numpy as np


def load_binary_stl_vertices(path: str | Path) -> np.ndarray:
    """
    Retourne un tableau (N, 3, 3) float32 : N triangles, 3 sommets par triangle.
    """
    p = Path(path)
    raw = p.read_bytes()
    if len(raw) < 84:
        return np.zeros((0, 3, 3), dtype=np.float32)
    n_tri = struct.unpack_from("<I", raw, 80)[0]
    expected = 84 + n_tri * 50
    if len(raw) < expected:
        return np.zeros((0, 3, 3), dtype=np.float32)
    out = np.empty((n_tri, 3, 3), dtype=np.float32)
    off = 84
    for i in range(n_tri):
        off += 12  # normal (skip)
        for k in range(3):
            out[i, k, 0] = struct.unpack_from("<f", raw, off)[0]
            off += 4
            out[i, k, 1] = struct.unpack_from("<f", raw, off)[0]
            off += 4
            out[i, k, 2] = struct.unpack_from("<f", raw, off)[0]
            off += 4
        off += 2  # attribute
    return out
