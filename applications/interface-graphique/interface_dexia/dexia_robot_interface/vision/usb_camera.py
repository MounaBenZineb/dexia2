"""Ouverture caméra USB pour l'interface (Linux V4L2 en priorité)."""

from __future__ import annotations

import os
import sys
import time
from typing import List, Optional, Union

try:
    import cv2  # type: ignore
except ImportError:  # pragma: no cover
    cv2 = None  # type: ignore


def _apis(prefer_v4l2: bool) -> List[int]:
    if cv2 is None:
        return []
    if sys.platform.startswith("linux") and prefer_v4l2:
        return [int(cv2.CAP_V4L2), int(cv2.CAP_ANY)]
    return [int(cv2.CAP_ANY)]


def _try_open(source: Union[int, str], prefer_v4l2: bool):
    if cv2 is None:
        return None
    for api in _apis(prefer_v4l2):
        cap = cv2.VideoCapture(source, api)
        if cap.isOpened():
            return cap
        cap.release()
    return None


def open_usb_capture(
    camera_device: str = "",
    camera_index: int = -1,
    *,
    prefer_v4l2: bool = True,
    warmup_reads: int = 10,
    warmup_delay_sec: float = 0.05,
) -> Optional["cv2.VideoCapture"]:
    """Ouvre une capture V4L2 ; effectue un court warmup de lecture.

    ``camera_device`` non vide (ex. ``/dev/video2``) est prioritaire sur ``camera_index``.
    ``camera_index < 0`` : essaie les indices 0..15.
    """
    if cv2 is None:
        return None
    device = (camera_device or "").strip()
    sources: List[Union[int, str]]
    if device:
        sources = [device]
    elif camera_index >= 0:
        sources = [camera_index]
    else:
        sources = list(range(16))

    for src in sources:
        cap = _try_open(src, prefer_v4l2)
        if cap is None:
            continue
        ok = False
        for _ in range(max(1, warmup_reads)):
            ret, frame = cap.read()
            if ret and frame is not None and getattr(frame, "size", 0) > 0:
                ok = True
                break
            time.sleep(max(0.0, warmup_delay_sec))
        if not ok:
            cap.release()
            continue
        return cap
    return None


def capture_env_settings() -> tuple[str, int, bool]:
    """Lit ``DEXIA_INTELLIGENT_CAMERA_DEVICE``, ``DEXIA_INTELLIGENT_CAMERA_INDEX``, ``DEXIA_INTELLIGENT_PREFER_V4L2``."""
    dev = os.environ.get("DEXIA_INTELLIGENT_CAMERA_DEVICE", "").strip()
    raw_idx = os.environ.get("DEXIA_INTELLIGENT_CAMERA_INDEX", "-1").strip()
    try:
        idx = int(float(raw_idx))
    except (TypeError, ValueError):
        idx = -1
    pv = os.environ.get("DEXIA_INTELLIGENT_PREFER_V4L2", "1").strip().lower()
    prefer = pv not in ("0", "false", "no", "off")
    return dev, idx, prefer
