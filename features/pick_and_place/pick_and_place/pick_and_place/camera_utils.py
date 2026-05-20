"""Ouverture caméra V4L2 — détection robuste des périphériques /dev/video*."""

from __future__ import annotations

import glob
import logging
import os
import sys
import time
from typing import List, Optional, Tuple, Union

import cv2

_LOG = logging.getLogger(__name__)

_BUILTIN_NAME_HINTS = (
    "integrated",
    "built-in",
    "builtin",
    "facetime",
    "ir camera",
)

_SKIP_NAME_HINTS = _BUILTIN_NAME_HINTS + ("metadata",)


def _apis(prefer_v4l2: bool) -> List[int]:
    if sys.platform.startswith("linux") and prefer_v4l2:
        return [int(cv2.CAP_V4L2), int(cv2.CAP_ANY)]
    return [int(cv2.CAP_ANY), int(cv2.CAP_V4L2)]


def _read_v4l_name(video_sysfs: str) -> str:
    name_path = os.path.join(video_sysfs, "name")
    try:
        with open(name_path, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def _is_builtin_name(name: str) -> bool:
    low = name.lower()
    return any(h in low for h in _BUILTIN_NAME_HINTS)


def _is_metadata_name(name: str) -> bool:
    return "metadata" in name.lower()


def enumerate_v4l_devices() -> List[Tuple[str, str, bool]]:
    """
    Liste les périphériques V4L2.

    Returns:
        [(/dev/videoN, sysfs_name, is_builtin), ...]
    """
    found: List[Tuple[str, str, bool]] = []
    for sysfs in sorted(glob.glob("/sys/class/video4linux/video*"), key=lambda p: int(p.rsplit("video", 1)[-1])):
        idx = os.path.basename(sysfs).replace("video", "")
        name = _read_v4l_name(sysfs)
        if _is_metadata_name(name):
            continue
        dev = f"/dev/video{idx}"
        if not os.path.exists(dev):
            continue
        found.append((dev, name or f"video{idx}", _is_builtin_name(name)))
    return found


def _try_open(source: Union[int, str], prefer_v4l2: bool) -> Optional[cv2.VideoCapture]:
    for api in _apis(prefer_v4l2):
        try:
            cap = cv2.VideoCapture(source, api)
        except Exception:
            continue
        if cap is not None and cap.isOpened():
            return cap
        if cap is not None:
            cap.release()
    return None


def _configure_capture(cap: cv2.VideoCapture, width: int, height: int) -> None:
    if width > 0:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    if height > 0:
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    try:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    except Exception:
        pass


def _warmup_read(
    cap: cv2.VideoCapture,
    reads: int,
    delay_sec: float,
    *,
    discard_initial: int = 3,
) -> bool:
    """Certaines USB nécessitent plusieurs lectures avant une image valide."""
    for _ in range(max(1, discard_initial)):
        cap.read()
        time.sleep(0.05)
    for _ in range(max(1, reads)):
        ret, frame = cap.read()
        if ret and frame is not None and getattr(frame, "size", 0) > 0:
            return True
        time.sleep(max(0.0, delay_sec))
    return cap.isOpened()


def build_probe_order(
    camera_device: str,
    camera_index: int,
    *,
    allow_builtin_fallback: bool,
) -> List[Tuple[Union[int, str], str]]:
    """
    Construit la liste (source, label) à tester.

    camera_index >= 0 : /dev/videoN + index N en priorité.
    camera_index < 0  : toutes les caméras USB puis intégrée si allow_builtin_fallback.
    """
    order: List[Tuple[Union[int, str], str]] = []
    seen: set[str] = set()

    def add(src: Union[int, str], label: str) -> None:
        key = str(src)
        if key in seen:
            return
        seen.add(key)
        order.append((src, label))

    device = (camera_device or "").strip()
    if device:
        add(device, device)
        return order

    if camera_index >= 0:
        add(f"/dev/video{camera_index}", f"/dev/video{camera_index}")
        add(camera_index, f"index {camera_index}")
        return order

    # Auto : USB d'abord, webcam PC en dernier recours
    devices = enumerate_v4l_devices()
    for dev, name, is_builtin in devices:
        if is_builtin:
            continue
        add(dev, f"{dev} ({name})")

    for i in (2, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15):
        add(i, f"index {i}")
        add(f"/dev/video{i}", f"/dev/video{i}")

    if allow_builtin_fallback:
        for dev, name, is_builtin in devices:
            if is_builtin:
                add(dev, f"{dev} ({name}) [builtin]")
        add(0, "index 0 [builtin]")

    return order


def open_camera_capture(
    *,
    camera_device: str = "",
    camera_index: int = -1,
    prefer_v4l2: bool = True,
    allow_builtin_fallback: bool = True,
    warmup_reads: int = 15,
    warmup_delay_sec: float = 0.08,
    frame_width: int = 0,
    frame_height: int = 0,
    open_retries: int = 2,
) -> tuple[Optional[cv2.VideoCapture], str, List[str]]:
    """
    Ouvre une capture. Retourne (cap, label, log_lines).

    Essaie chaque source plusieurs fois (USB lente au branchement).
    """
    log: List[str] = []
    devices = enumerate_v4l_devices()
    if devices:
        log.append("Périphériques V4L2 détectés:")
        for dev, name, is_builtin in devices:
            tag = " [PC]" if is_builtin else " [USB?]"
            log.append(f"  {dev}: {name}{tag}")
    else:
        log.append("Aucun /dev/video* trouvé (caméra branchée ? groupe video ?)")

    sources = build_probe_order(
        camera_device, camera_index, allow_builtin_fallback=allow_builtin_fallback
    )
    if not sources:
        log.append("Aucune source caméra à tester.")
        return None, "", log

    for src, label in sources:
        for attempt in range(max(1, open_retries)):
            cap = _try_open(src, prefer_v4l2)
            if cap is None:
                log.append(f"Échec ouverture {label} (tentative {attempt + 1})")
                time.sleep(0.3)
                continue
            _configure_capture(cap, frame_width, frame_height)
            if _warmup_read(cap, warmup_reads, warmup_delay_sec):
                log.append(f"OK: {label}")
                return cap, label, log
            cap.release()
            log.append(f"Ouvert mais pas de frame: {label}")
            time.sleep(0.3)

    log.append(
        "Aucune caméra utilisable. Essayez: "
        "camera_device:=/dev/videoX ou v4l2-ctl --list-devices"
    )
    return None, "", log
