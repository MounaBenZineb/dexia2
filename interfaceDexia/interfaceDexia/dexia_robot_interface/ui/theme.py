"""Couleurs et logo DEXIA — charte graphique (Imperial Blue, Bright Amber, Carbon, Porcelain)."""

from __future__ import annotations

from pathlib import Path

_UI_DIR = Path(__file__).resolve().parent

# Charte officielle
DEXIA_BLUE = "#272767"
DEXIA_AMBER = "#FFCE0A"
DEXIA_BLACK = "#212121"
DEXIA_PORCELAIN = "#FDFFFC"

LOGO_PATH = _UI_DIR / "image" / "DEXIA.png"

# Logo barre supérieure — compact (type barre studio fine)
TOOLBAR_LOGO_HEIGHT_PX = 38


def dexia_logo_pixmap(
    max_height_px: int = 44,
    *,
    device_pixel_ratio: float = 1.0,
):
    """Charge ``DEXIA.png`` et le redimensionne (lissage). ``device_pixel_ratio`` améliore la netteté sur écrans HiDPI."""
    from PySide6.QtCore import Qt
    from PySide6.QtGui import QPixmap

    if not LOGO_PATH.is_file():
        return None
    p = QPixmap(str(LOGO_PATH))
    if p.isNull():
        return None
    dpr = max(1.0, float(device_pixel_ratio))
    # Mise à l’échelle en pixels physiques pour un rendu net sur PNG / Retina
    target_h = max(1, int(round(max_height_px * dpr)))
    scaled = p.scaledToHeight(target_h, Qt.TransformationMode.SmoothTransformation)
    scaled.setDevicePixelRatio(dpr)
    return scaled


def dexia_toolbar_logo_pixmap(device_pixel_ratio: float = 1.0):
    """Logo large pour la barre principale (PNG charte)."""
    return dexia_logo_pixmap(
        TOOLBAR_LOGO_HEIGHT_PX,
        device_pixel_ratio=device_pixel_ratio,
    )
