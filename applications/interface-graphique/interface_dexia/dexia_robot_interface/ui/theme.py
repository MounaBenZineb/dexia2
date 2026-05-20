"""DeXia design system (strict 4-color palette + rgba overlays)."""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from PySide6.QtCore import QSettings

from dexia_robot_interface.robot.urdf_paths import dexia_repo_root

_UI_DIR = Path(__file__).resolve().parent


def _resolve_logo_path() -> Path:
    """Logo file: env DEXIA_LOGO_PATH, then dexia_final ``image/Dexia.png``, then ws parent layout, then bundled ui/image."""
    env = os.environ.get("DEXIA_LOGO_PATH", "").strip()
    if env:
        p = Path(env).expanduser()
        if p.is_file():
            return p
    for name in ("Dexia.png", "DEXIA.png"):
        repo_img = dexia_repo_root() / "image" / name
        if repo_img.is_file():
            return repo_img
    here = Path(__file__).resolve().parent
    cur = here
    for _ in range(14):
        for rel in (
            cur / "applications" / "interface-graphique" / "image" / "Dexia.png",
            cur / "dexia_interface" / "image" / "Dexia.png",
        ):
            if rel.is_file():
                return rel
        if cur.parent == cur:
            break
        cur = cur.parent
    for name in ("Dexia.png", "DEXIA.png"):
        bundled = here / "image" / name
        if bundled.is_file():
            return bundled
    return here / "image" / "DEXIA.png"

DEXIA_PORCELAIN = "#fdfffc"
DEXIA_BLACK = "#212121"
DEXIA_BLUE = "#272767"
DEXIA_AMBER = "#ffce0a"

THEME_DARK = "dark"
THEME_LIGHT = "light"
_THEME_KEY = "ui/theme_mode"

LOGO_PATH = _resolve_logo_path()
TOOLBAR_LOGO_HEIGHT_PX = 36


@dataclass(frozen=True)
class ThemeTokens:
    mode: str
    page_bg: str
    panel_bg: str
    panel_alt: str
    text: str
    text_muted: str
    primary: str
    accent: str
    border: str
    overlay_soft: str
    overlay_medium: str
    overlay_hard: str


def _theme_tokens(mode: str) -> ThemeTokens:
    if mode == THEME_LIGHT:
        return ThemeTokens(
            mode=THEME_LIGHT,
            page_bg="#f2f5fc",
            panel_bg="#fdfffc",
            panel_alt="rgba(39,39,103,0.07)",
            text=DEXIA_BLACK,
            text_muted="rgba(33,33,33,0.58)",
            primary=DEXIA_BLUE,
            accent=DEXIA_AMBER,
            border="rgba(39,39,103,0.22)",
            overlay_soft="rgba(39,39,103,0.07)",
            overlay_medium="rgba(39,39,103,0.14)",
            overlay_hard="rgba(39,39,103,0.26)",
        )
    return ThemeTokens(
        mode=THEME_DARK,
        page_bg="#12141a",
        panel_bg="rgba(32,36,52,0.92)",
        panel_alt="rgba(52,58,82,0.55)",
        text=DEXIA_PORCELAIN,
        text_muted="rgba(253,255,252,0.62)",
        primary=DEXIA_BLUE,
        accent=DEXIA_AMBER,
        border="rgba(253,255,252,0.14)",
        overlay_soft="rgba(253,255,252,0.06)",
        overlay_medium="rgba(253,255,252,0.11)",
        overlay_hard="rgba(253,255,252,0.18)",
    )


def saved_theme_mode() -> str:
    raw = str(QSettings("Dexia", "DexiaRobotInterface").value(_THEME_KEY, THEME_DARK))
    return THEME_LIGHT if raw == THEME_LIGHT else THEME_DARK


def persist_theme_mode(mode: str) -> None:
    m = THEME_LIGHT if mode == THEME_LIGHT else THEME_DARK
    QSettings("Dexia", "DexiaRobotInterface").setValue(_THEME_KEY, m)


def dexia_logo_pixmap(max_height_px: int = 44, *, device_pixel_ratio: float = 1.0):
    from PySide6.QtCore import Qt
    from PySide6.QtGui import QPixmap

    if not LOGO_PATH.is_file():
        return None
    pix = QPixmap(str(LOGO_PATH))
    if pix.isNull():
        return None
    dpr = max(1.0, float(device_pixel_ratio))
    target_h = max(1, int(round(max_height_px * dpr)))
    scaled = pix.scaledToHeight(target_h, Qt.TransformationMode.SmoothTransformation)
    scaled.setDevicePixelRatio(dpr)
    return scaled


def dexia_toolbar_logo_pixmap(device_pixel_ratio: float = 1.0):
    return dexia_logo_pixmap(TOOLBAR_LOGO_HEIGHT_PX, device_pixel_ratio=device_pixel_ratio)


def dexia_app_stylesheet(mode: str | None = None) -> str:
    t = _theme_tokens(mode or saved_theme_mode())
    is_light = t.mode == THEME_LIGHT
    topbar_text = DEXIA_PORCELAIN
    accent_soft = "rgba(255,206,10,0.18)"
    accent_medium = "rgba(255,206,10,0.30)"
    accent_hard = "rgba(255,206,10,0.52)"
    topbar_grad = (
        f"qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #3a3f9c, stop:1 {DEXIA_BLUE})"
        if is_light
        else "qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #1e2129, stop:1 #0a0b0f)"
    )
    workspace_mesh = (
        "qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 rgba(39,39,103,0.05), stop:0.5 rgba(255,206,10,0.04), stop:1 rgba(39,39,103,0.09))"
        if is_light
        else "qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 rgba(255,255,255,0.02), stop:1 rgba(39,39,103,0.14))"
    )
    return f"""
QMainWindow, QWidget {{
    background: {t.page_bg};
    color: {t.text};
    font-family: "Inter", "Segoe UI", "IBM Plex Sans", system-ui, sans-serif;
    font-size: 13px;
}}
QAbstractScrollArea {{
    background: transparent;
}}
QScrollBar:vertical {{
    width: 10px;
    margin: 4px 2px 4px 0;
    background: {t.overlay_soft};
    border-radius: 5px;
    border: none;
}}
QScrollBar::handle:vertical {{
    min-height: 36px;
    background: {t.overlay_medium};
    border-radius: 5px;
    margin: 2px;
}}
QScrollBar::handle:vertical:hover {{
    background: {accent_medium};
}}
QScrollBar:horizontal {{
    height: 10px;
    margin: 0 0 4px 0;
    background: {t.overlay_soft};
    border-radius: 5px;
    border: none;
}}
QScrollBar::handle:horizontal {{
    min-width: 36px;
    background: {t.overlay_medium};
    border-radius: 5px;
    margin: 2px;
}}
QScrollBar::handle:horizontal:hover {{
    background: {accent_medium};
}}
QScrollBar::add-line, QScrollBar::sub-line {{
    width: 0;
    height: 0;
    border: none;
}}
QToolTip {{
    background: {DEXIA_BLACK if is_light else DEXIA_BLUE};
    color: {DEXIA_PORCELAIN};
    border: 1px solid {accent_medium};
    border-radius: 8px;
    padding: 8px 10px;
    font-weight: 600;
}}
#TopToolbar {{
    background: {topbar_grad};
    border-bottom: 1px solid {accent_hard};
    min-height: 54px;
}}
#TopToolbar QLabel {{ background: transparent; color: {topbar_text}; }}
#TopToolbar QRadioButton {{
    background: transparent;
    color: {topbar_text};
    font-weight: 700;
}}
#TopToolbar QRadioButton::indicator {{
    width: 13px;
    height: 13px;
    border-radius: 6px;
    border: 1px solid {accent_medium};
    background: rgba(253,255,252,0.08);
}}
#TopToolbar QRadioButton::indicator:checked {{
    background: {DEXIA_AMBER};
    border-color: {DEXIA_AMBER};
}}
#BrandWordmark {{ color: {topbar_text}; font-weight: 900; letter-spacing: 0.8px; }}
#BrandTagline {{ color: {DEXIA_AMBER}; font-size: 11px; font-weight: 800; }}
#ToolbarMenuBtn, #ConnStatusMenuBtn {{
    background: rgba(253,255,252,0.08);
    color: {topbar_text};
    border: 1px solid rgba(253,255,252,0.24);
    border-radius: 14px;
    padding: 5px 11px;
    font-weight: 700;
}}
#ToolbarMenuBtn:hover, #ConnStatusMenuBtn:hover {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}
#ToolbarMenuBtn:pressed, #ConnStatusMenuBtn:pressed {{
    background: {accent_medium};
}}
#ConnStatusMenuBtn[state="on"] {{
    color: {DEXIA_AMBER};
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}
#ThemeToggleBtn {{
    min-width: 104px;
    padding: 5px 12px;
    border-radius: 14px;
    border: 1px solid rgba(253,255,252,0.26);
    background: rgba(253,255,252,0.10);
    color: {topbar_text};
    font-weight: 700;
}}
#ThemeToggleBtn:hover {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}
#ThemeToggleBtn:pressed {{
    background: {accent_medium};
}}
#ThemeToggleBtn[mode="light"] {{
    border-color: rgba(255,206,10,0.78);
    background: rgba(255,206,10,0.20);
    color: {topbar_text};
}}
#StudioUndoBtn, #StudioRedoBtn, #StudioPlayBtn, #StudioStopBtn {{
    border-radius: 15px;
    min-width: 30px; max-width: 30px; min-height: 30px; max-height: 30px;
    font-weight: 900;
}}
#StudioUndoBtn, #StudioRedoBtn {{
    background: rgba(253,255,252,0.08);
    color: {topbar_text};
    border: 1px solid rgba(253,255,252,0.24);
}}
#StudioUndoBtn:hover, #StudioRedoBtn:hover {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}
#StudioUndoBtn:pressed, #StudioRedoBtn:pressed {{
    background: rgba(253,255,252,0.14);
}}
#StudioPlayBtn {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
    border: 1px solid {DEXIA_AMBER};
}}
#StudioPlayBtn:hover {{
    background: #ffe14d;
    border-color: #ffe14d;
}}
#StudioPlayBtn:pressed {{
    background: #e6b800;
    border-color: #e6b800;
}}
#StudioStopBtn {{
    background: rgba(253,255,252,0.08);
    color: {topbar_text};
    border: 1px solid rgba(253,255,252,0.24);
}}
#StudioStopBtn:hover {{
    border-color: rgba(255,120,120,0.85);
    background: rgba(255,80,80,0.15);
}}
#StudioStopBtn:pressed {{
    background: rgba(255,80,80,0.28);
}}
#EStopButton {{
    background: {DEXIA_BLACK};
    color: {DEXIA_AMBER};
    border: 1px solid {DEXIA_AMBER};
    border-radius: 16px;
    font-weight: 900;
    padding: 4px 10px;
}}
#EStopButton:hover {{ background: {DEXIA_AMBER}; color: {DEXIA_BLACK}; }}
#EStopButton:pressed {{
    background: #e6b800;
    color: {DEXIA_BLACK};
    border-color: #e6b800;
}}
#StudioAddPositionBtn {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
    border: 1px solid {DEXIA_AMBER};
    border-radius: 16px;
    font-weight: 800;
    min-height: 30px;
}}
#HeaderShell {{
    background: {topbar_grad};
    border-bottom: 1px solid {accent_hard};
    color: {topbar_text};
}}
#HeaderTitle {{
    background: transparent;
    color: {topbar_text};
    font-size: 19px;
    font-weight: 900;
    letter-spacing: 0.5px;
}}
#HeaderSubtitle {{
    background: transparent;
    color: rgba(253,255,252,0.88);
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.4px;
}}
#SegmentNav {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 rgba(253,255,252,0.08), stop:1 rgba(255,206,10,0.12));
    border: 1px solid rgba(253,255,252,0.20);
    border-radius: 15px;
    padding: 3px;
}}
#SegmentBtn {{
    background: transparent;
    border: 1px solid transparent;
    color: rgba(253,255,252,0.86);
    border-radius: 12px;
    min-height: 30px;
    padding: 4px 14px;
    font-size: 11px;
    font-weight: 800;
    letter-spacing: 0.4px;
}}
#SegmentBtn:hover {{
    border-color: rgba(253,255,252,0.30);
    background: rgba(253,255,252,0.06);
}}
#SegmentBtn:pressed {{
    background: rgba(253,255,252,0.10);
}}
#SegmentBtn:checked {{
    background: {DEXIA_AMBER};
    border-color: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
    padding-left: 16px;
    padding-right: 16px;
}}
#AppCentral {{
    background: {t.page_bg};
}}
#WorkspaceArea {{
    background: {workspace_mesh};
    border-top: 1px solid rgba(255,206,10,0.22);
}}
#MainPaneCard, #SidePaneCard {{
    background: {t.panel_bg};
    border: 1px solid {t.border};
    border-radius: 24px;
}}
#MainPaneCard {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {t.panel_bg}, stop:1 rgba(39,39,103,0.06));
}}
#SidePaneCard {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {t.panel_bg}, stop:1 rgba(255,206,10,0.06));
}}
#LeftNavRail {{
    max-width: 0px;
    min-width: 0px;
    border: none;
    background: transparent;
}}
#WorkspaceMonitorSplitter::handle,
#WorkspaceMonitorSplitterHandle {{
    background: {t.overlay_soft};
    border-left: 1px solid {t.border};
    border-right: 1px solid {t.border};
}}
#WorkspaceMonitorSplitterHandle:hover {{
    background: {accent_soft};
    border-left: 1px solid {accent_medium};
    border-right: 1px solid {accent_medium};
}}
#WorkspaceMonitorSplitterGrip {{ color: {DEXIA_BLUE}; font-weight: 800; }}

#ModernCard, #SurfaceCard, #ViewerCard, #RobotTelemetryCard, #ViewerFooterCard, #DexiaPlaceholderPage {{
    background: {t.panel_bg};
    border: 1px solid {t.border};
    border-radius: 22px;
}}
#ControlPanel, #RobotViewerPanel, #BlockProgrammingPanel {{
    background: transparent;
}}
#BlocklyWebView {{
    border: 1px solid {t.border};
    border-radius: 16px;
    min-height: 320px;
}}
#PuzzlePaletteWrap {{
    background: {t.panel_bg};
    border: 1px solid {t.border};
    border-radius: 20px;
}}
#PuzzlePaletteHeader {{
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-weight: 900;
    font-size: 15px;
    letter-spacing: 0.02em;
}}
#PuzzlePaletteHint {{
    color: {t.text_muted};
    font-size: 11px;
    font-weight: 600;
}}
#PuzzleWorkspace {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {t.panel_bg}, stop:1 {t.overlay_soft});
    border: 1px solid {t.border};
    border-radius: 20px;
}}
#PuzzleWorkspaceTitle {{
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-weight: 900;
    font-size: 14px;
}}
#PuzzleToolbarBtn {{
    background: {t.panel_alt};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 12px;
    font-weight: 800;
    padding: 6px 14px;
    min-height: 32px;
}}
#PuzzleToolbarBtn:hover {{
    border-color: {DEXIA_AMBER};
    color: {DEXIA_AMBER if not is_light else DEXIA_BLUE};
}}
#PuzzleChain, #PuzzleChainNested {{
    background: transparent;
}}
#PuzzleBlock {{
    background: transparent;
}}
#PuzzleBlockMiniBtn {{
    background: rgba(33,33,33,0.08);
    color: {DEXIA_BLACK if is_light else t.text};
    border: 1px solid rgba(39,39,103,0.2);
    border-radius: 8px;
    font-weight: 900;
    font-size: 14px;
}}
#PuzzleBlockMiniBtn:hover {{
    background: rgba(255,80,80,0.15);
    border-color: rgba(255,80,80,0.5);
    color: #b71c1c;
}}
#PuzzleSpin, #PuzzleCombo {{
    background: {t.panel_bg};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 10px;
    padding: 4px 8px;
    min-height: 30px;
    font-weight: 700;
}}
#PuzzleSpin:focus, #PuzzleCombo:focus {{
    border-color: {DEXIA_AMBER};
}}
#PuzzleTinyLab {{
    color: {t.text_muted};
    font-size: 11px;
    font-weight: 800;
}}
#MBlockCategoryRail {{
    background: {t.panel_bg};
    border: 1px solid {t.border};
    border-radius: 16px;
}}
#MBlockCategoryBtn {{
    background: {t.overlay_soft};
    border: 1px solid {t.border};
    border-radius: 12px;
    padding: 2px;
}}
#MBlockCategoryBtn:hover {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}
#MBlockCategoryBtn:checked {{
    background: {accent_soft};
    border: 2px solid {DEXIA_AMBER};
}}
#MBlockCategoryCaption {{
    background: transparent;
    color: {t.text};
    font-size: 10px;
    font-weight: 800;
}}
#MBlockPaletteItem {{
    background: transparent;
}}
#MBlockScriptSurface {{
    border-radius: 14px;
    border: none;
}}
#PuzzleBlockScratchDel {{
    background: rgba(255,255,255,0.22);
    color: #ffffff;
    border: 1px solid rgba(255,255,255,0.45);
    border-radius: 14px;
    font-weight: 900;
    font-size: 16px;
}}
#PuzzleBlockScratchDel:hover {{
    background: rgba(255,100,100,0.35);
    border-color: rgba(255,200,200,0.9);
}}
#PuzzleScratchInputLab {{
    color: rgba(255,255,255,0.9);
    font-size: 12px;
    font-weight: 700;
    background: transparent;
}}
#ScratchSlotSpin, #ScratchSlotCombo {{
    background: #ffffff;
    color: {DEXIA_BLACK};
    border: 1px solid rgba(0,0,0,0.12);
    border-radius: 14px;
    padding: 3px 8px;
    min-height: 30px;
    font-weight: 700;
}}
#ScratchSlotSpin:focus, #ScratchSlotCombo:focus {{
    border: 2px solid {DEXIA_AMBER};
}}
#PuzzleLoopInner {{
    background: rgba(0,0,0,0.14);
    border-radius: 12px;
    border: 1px dashed rgba(255,255,255,0.28);
}}
#SectionTitle {{
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-weight: 900;
    font-size: 17px;
    letter-spacing: 0.02em;
}}
#SectionHint {{
    color: {t.text_muted};
    font-size: 11px;
    font-weight: 600;
    letter-spacing: 0.03em;
}}
#PrimaryBtn, #ViewerActionBtn, #SavePoseBtn {{
    background: {DEXIA_BLUE};
    color: {DEXIA_PORCELAIN};
    border: 1px solid {DEXIA_AMBER};
    border-radius: 14px;
    font-weight: 800;
    min-height: 36px;
    padding: 8px 12px;
}}
#PrimaryBtn:hover, #ViewerActionBtn:hover, #SavePoseBtn:hover {{
    background: {DEXIA_BLACK};
    color: {DEXIA_AMBER};
}}
#PrimaryBtn:pressed, #ViewerActionBtn:pressed, #SavePoseBtn:pressed {{
    background: {DEXIA_BLUE};
    color: {DEXIA_PORCELAIN};
    border-color: #ffe566;
}}
#SecondaryBtn, #ViewerResetBtn, #ViewerZoomBtn, #LearnModeBtn, #GhostBtn {{
    background: {t.panel_alt};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 14px;
    font-weight: 700;
    min-height: 34px;
    padding: 7px 12px;
}}
#SecondaryBtn:hover, #ViewerResetBtn:hover, #ViewerZoomBtn:hover, #LearnModeBtn:hover, #GhostBtn:hover {{
    border-color: {DEXIA_AMBER};
    color: {DEXIA_AMBER if not is_light else DEXIA_BLUE};
    background: {t.panel_bg if is_light else t.panel_alt};
}}
#SecondaryBtn:pressed, #ViewerResetBtn:pressed, #ViewerZoomBtn:pressed, #LearnModeBtn:pressed, #GhostBtn:pressed {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}

#ViewerResetBtn:checked {{
    border-color: {DEXIA_AMBER};
    background: {accent_soft};
}}

/* Barre trajectoire : Enregistrer / Lancer / Effacer / 0 */
#TrajectoryToolbar {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {t.overlay_soft}, stop:1 rgba(255,206,10,0.06));
    border: 1px solid {t.border};
    border-radius: 18px;
}}
#TrajectoryCountLabel {{
    color: {t.text_muted};
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 0.04em;
    padding-left: 4px;
}}
#TrajSaveBtn {{
    background: {t.panel_alt};
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    border: 2px solid rgba(255,206,10,0.65);
    border-radius: 14px;
    font-weight: 800;
    font-size: 12px;
    letter-spacing: 0.12em;
    min-height: 38px;
    padding: 8px 16px;
}}
#TrajSaveBtn:hover {{
    background: {accent_soft};
    border-color: {DEXIA_AMBER};
}}
#TrajSaveBtn:pressed {{
    background: rgba(255,206,10,0.22);
}}
#TrajSaveBtn:disabled {{
    color: {t.text_muted};
    border-color: {t.border};
    background: {t.overlay_soft};
}}

#TrajPlayBtn {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {DEXIA_BLUE}, stop:1 rgba(39,39,103,0.88));
    color: {DEXIA_PORCELAIN};
    border: 2px solid {DEXIA_AMBER};
    border-radius: 14px;
    font-weight: 800;
    font-size: 12px;
    letter-spacing: 0.06em;
    min-height: 38px;
    padding: 8px 18px;
}}
#TrajPlayBtn:hover {{
    background: {DEXIA_BLACK};
    color: {DEXIA_AMBER};
}}
#TrajPlayBtn:pressed {{
    border-color: #ffe566;
}}
#TrajPlayBtn:disabled {{
    color: rgba(253,255,252,0.45);
    border-color: {t.border};
    background: {t.overlay_medium};
}}

#TrajClearBtn {{
    background: transparent;
    color: {t.text_muted};
    border: 1px dashed {t.border};
    border-radius: 12px;
    font-weight: 700;
    font-size: 11px;
    min-height: 34px;
    padding: 6px 12px;
}}
#TrajClearBtn:hover {{
    color: {t.text};
    border-style: solid;
    border-color: {DEXIA_AMBER};
    background: {t.overlay_soft};
}}
#TrajClearBtn:disabled {{
    color: rgba(128,128,128,0.5);
    border-color: {t.border};
}}

/* Même famille géométrique que Enregistrer / Lancer : rectangle arrondi, pas de pastille ovale. */
#TrajHomeBtn {{
    background: {t.panel_alt};
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    border: 2px solid rgba(255,206,10,0.65);
    border-radius: 14px;
    font-weight: 800;
    font-size: 12px;
    letter-spacing: 0.08em;
    min-height: 38px;
    padding: 8px 14px;
}}
#TrajHomeBtn:hover {{
    background: {accent_soft};
    border-color: {DEXIA_AMBER};
}}
#TrajHomeBtn:pressed {{
    background: rgba(255,206,10,0.22);
}}
#TrajHomeBtn:disabled {{
    color: {t.text_muted};
    border-color: {t.border};
    background: {t.overlay_soft};
}}

#StatusChip {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 {t.overlay_soft}, stop:1 rgba(255,206,10,0.10));
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 12px;
    padding: 5px 11px;
    font-size: 11px;
    font-weight: 900;
    letter-spacing: 0.4px;
}}
#StatusChip[state="ok"] {{
    border-color: {DEXIA_AMBER};
    color: {DEXIA_AMBER if not is_light else DEXIA_BLUE};
}}
#StatusChip[state="idle"] {{
    border-color: {t.border};
    color: {t.text_muted};
}}
#JointAxisLabel {{
    background: transparent;
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-size: 12px;
    font-weight: 800;
    letter-spacing: 0.02em;
    padding: 2px 4px 2px 0;
}}
#JointSlider {{
    background: transparent;
    color: {DEXIA_AMBER};
    font-size: 11px;
    font-weight: 900;
    min-height: 26px;
}}
#JointSlider::groove:horizontal {{
    height: 12px;
    border-radius: 6px;
    background: {t.overlay_medium};
}}
#JointSlider::add-page:horizontal {{
    background: {t.overlay_medium};
    border-radius: 6px;
}}
#JointSlider::sub-page:horizontal {{
    background: qlineargradient(x1:0,y1:0,x2:1,y2:0, stop:0 {DEXIA_BLUE}, stop:1 rgba(39,39,103,0.75));
    border-radius: 6px;
}}
#JointSlider::handle:horizontal {{
    width: 22px;
    margin: -7px 0;
    border-radius: 11px;
    border: 2px solid {DEXIA_BLUE};
    background: {DEXIA_AMBER};
}}
#JointSlider::handle:horizontal:hover {{
    background: #ffe566;
    border-color: #ffe566;
}}
#JointSlider::handle:horizontal:pressed {{
    background: #e6b800;
    border-color: {DEXIA_BLACK};
}}
#FabriValuePill {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
    border: 1px solid rgba(39,39,103,0.35);
    border-radius: 12px;
    font-weight: 900;
    font-size: 11px;
    padding: 3px 5px;
}}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QListWidget {{
    background: {t.panel_alt};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 12px;
    padding: 6px 9px;
}}
QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {{
    border-color: {DEXIA_AMBER};
}}
QTabWidget::pane {{
    border: 1px solid {t.border};
    border-radius: 14px;
    background: {t.panel_bg};
}}
QTabBar::tab {{
    background: {t.panel_alt};
    color: {t.text_muted};
    border: 1px solid {t.border};
    border-bottom: none;
    border-top-left-radius: 12px;
    border-top-right-radius: 12px;
    min-height: 32px;
    padding: 9px 14px;
    font-weight: 800;
}}
QTabBar::tab:hover {{
    color: {t.text};
    border-color: {accent_medium};
    background: {t.panel_bg};
}}
QTabBar::tab:selected {{
    background: {t.panel_bg};
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    border-color: {DEXIA_AMBER};
}}
QMenu#ToolbarDropdownMenu {{
    background: {t.panel_bg};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 10px;
    padding: 6px 0;
}}
QMenu#ToolbarDropdownMenu::item {{
    padding: 8px 16px;
}}
QMenu#ToolbarDropdownMenu::item:selected {{
    background: {accent_soft};
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
}}
QGroupBox {{
    border: 1px solid {t.border};
    border-radius: 14px;
    margin-top: 12px;
    background: {t.panel_alt};
    font-weight: 700;
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
}}
QStatusBar {{
    background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 {DEXIA_BLUE if is_light else "#1a1c24"}, stop:1 {DEXIA_BLUE if is_light else DEXIA_BLACK});
    color: {DEXIA_PORCELAIN};
    border-top: 1px solid {accent_hard};
    font-weight: 600;
    padding: 2px 0;
}}
#RvizViewport, #Arm3DHost {{
    background: {DEXIA_BLACK};
    color: {DEXIA_PORCELAIN};
    border: 1px solid {accent_medium};
    border-radius: 14px;
}}

#TelemetryToggleBtn {{
    min-width: 28px;
    min-height: 28px;
    border-radius: 10px;
    background: rgba(255,255,255,0.06);
    border: 1px solid {t.border};
}}
#TelemetryToggleBtn:hover {{
    border-color: {DEXIA_AMBER};
    background: {t.overlay_soft};
}}

#TelemetryTitle {{
    font-weight: 900;
    letter-spacing: 0.02em;
    color: {t.text};
}}

#TelemetryBody {{
    background: transparent;
}}

#ViewerStopPanel {{
    background: qradialgradient(cx:0.5, cy:0.38, radius:0.95, stop:0 rgba(255,206,10,0.16), stop:0.55 rgba(39,39,103,0.06), stop:1 rgba(39,39,103,0.03));
    border: 1px solid {accent_medium};
    border-radius: 20px;
    margin: 0px;
    padding: 0px;
}}

#ViewerStopMessage {{
    color: {DEXIA_AMBER if not is_light else DEXIA_BLUE};
    font-size: 18px;
    font-weight: 800;
    letter-spacing: 0.04em;
    background: transparent;
}}

#BigStopBtn {{
    background: {DEXIA_BLACK};
    color: {DEXIA_AMBER};
    border: 1px solid {DEXIA_AMBER};
    border-radius: 14px;
    font-weight: 900;
    min-height: 40px;
}}
#BigStopBtn:hover {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
}}
#BigStopBtn:pressed {{
    background: #e6b800;
    color: {DEXIA_BLACK};
}}
QCheckBox {{
    spacing: 10px;
    color: {t.text};
    font-weight: 600;
}}
QCheckBox::indicator {{
    width: 18px;
    height: 18px;
    border-radius: 5px;
    border: 1px solid {t.border};
    background: {t.panel_alt};
}}
QCheckBox::indicator:checked {{
    background: {DEXIA_AMBER};
    border: 2px solid {DEXIA_AMBER};
}}
QCheckBox::indicator:hover {{
    border-color: {DEXIA_AMBER};
}}
#BlockWorkspaceScroll {{
    background: transparent;
    border: none;
}}
#WorkspaceTrashBtn {{
    background: {DEXIA_BLACK};
    color: {DEXIA_AMBER};
    border: 1px solid {DEXIA_AMBER};
    border-radius: 12px;
    font-size: 18px;
    font-weight: 900;
}}
#WorkspaceTrashBtn:hover {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
}}
#WorkspaceMiniBtn {{
    background: {t.panel_alt};
    color: {DEXIA_BLUE if is_light else DEXIA_PORCELAIN};
    border: 1px solid {t.border};
    border-radius: 10px;
    font-size: 22px;
    font-weight: 900;
}}
#WorkspaceMiniBtn:hover {{
    border-color: {DEXIA_AMBER};
    color: {DEXIA_AMBER};
}}
#WorkspaceTitle {{
    background: transparent;
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-size: 24px;
    font-weight: 900;
}}
#PaletteTitle {{
    color: {DEXIA_BLUE if is_light else DEXIA_AMBER};
    font-size: 20px;
    font-weight: 900;
}}
#PaletteHintText, #SectionHint {{
    color: {t.text_muted};
}}
#WindowChromeMinBtn, #WindowChromeMaxBtn {{
    background: rgba(253,255,252,0.10);
    color: {topbar_text};
    border: 1px solid rgba(253,255,252,0.22);
    border-radius: 9px;
}}
#WindowChromeMinBtn:hover, #WindowChromeMaxBtn:hover {{
    background: rgba(253,255,252,0.20);
    border-color: {DEXIA_AMBER};
}}
#WindowChromeMinBtn:pressed, #WindowChromeMaxBtn:pressed {{
    background: {accent_soft};
}}
#WindowChromeCloseBtn {{
    background: rgba(253,255,252,0.10);
    color: {topbar_text};
    border: 1px solid rgba(253,255,252,0.22);
    border-radius: 9px;
}}
#WindowChromeCloseBtn:hover {{
    background: #e53935;
    color: #ffffff;
    border-color: #ff7961;
}}
#WindowChromeCloseBtn:pressed {{
    background: #c62828;
}}
#ArmModeBar {{
    background: {t.panel_alt};
    border-bottom: 1px solid {t.border};
}}
#ArmModeBarTitle {{
    color: {t.text_muted};
    font-weight: 800;
    font-size: 11px;
    letter-spacing: 0.12em;
    text-transform: uppercase;
    padding-right: 8px;
}}
#ArmModeBtn {{
    background: {t.panel_bg};
    color: {t.text};
    border: 1px solid {t.border};
    border-radius: 12px;
    font-weight: 800;
    font-size: 12px;
    padding: 8px 12px;
}}
#ArmModeBtn:hover {{
    border-color: {accent_medium};
}}
#ArmModeBtn:checked {{
    background: {DEXIA_AMBER};
    color: {DEXIA_BLACK};
    border-color: {DEXIA_AMBER};
}}
#MainBodyContainer {{
    background: transparent;
    border: none;
}}
#MainBodyInner {{
    background: transparent;
}}
#ModeLockedOverlay {{
    background: {"qradialgradient(cx:0.5,cy:0.38,radius:0.92,fx:0.5,fy:0.38, stop:0 rgba(255,206,10,0.14), stop:0.35 rgba(253,255,252,0.38), stop:0.7 rgba(253,255,252,0.62), stop:1 rgba(230,235,248,0.88))"
    if is_light
    else "qradialgradient(cx:0.5,cy:0.40,radius:0.95,fx:0.5,fy:0.40, stop:0 rgba(255,206,10,0.11), stop:0.38 rgba(22,26,38,0.58), stop:1 rgba(4,5,10,0.90))"};
    border: none;
}}
#ModeLockedCard {{
    background: {"qlineargradient(x1:0.5,y1:0,x2:0.5,y2:1, stop:0 #ffffff, stop:0.55 #fdfffc, stop:1 rgba(236,240,252,0.98))"
    if is_light
    else "qlineargradient(x1:0.5,y1:0,x2:0.5,y2:1, stop:0 rgba(48,54,72,0.96), stop:1 rgba(22,26,36,0.98))"};
    border: 1px solid {"rgba(39,39,103,0.12)" if is_light else "rgba(255,255,255,0.12)"};
    border-radius: 28px;
}}
#ModeLockedLogoFrame {{
    background: {"qradialgradient(cx:0.5,cy:0.5,radius:0.85,fx:0.5,fy:0.45, stop:0 rgba(255,206,10,0.10), stop:1 rgba(39,39,103,0.04))"
    if is_light
    else "qradialgradient(cx:0.5,cy:0.5,radius:0.85,fx:0.5,fy:0.45, stop:0 rgba(255,206,10,0.08), stop:1 rgba(255,255,255,0.04))"};
    border: 1px solid {"rgba(39,39,103,0.09)" if is_light else "rgba(255,255,255,0.08)"};
    border-radius: 24px;
}}
#ModeLockedKicker {{
    color: {t.text_muted};
    font-size: 10px;
    font-weight: 800;
    letter-spacing: 0.32em;
    padding: 2px 0 0 0;
}}
#ModeLockedAccent {{
    background: qlineargradient(x1:0,y1:0.5,x2:1,y2:0.5, stop:0 rgba(39,39,103,0.0), stop:0.35 {DEXIA_AMBER}, stop:0.65 {DEXIA_AMBER}, stop:1 rgba(39,39,103,0.0));
    border: none;
    border-radius: 2px;
    min-width: 72px;
    max-width: 120px;
}}
#ModeLockedCaption {{
    background: transparent;
}}
#ModeLockedHintPill {{
    background: {"rgba(39,39,103,0.06)" if is_light else "rgba(255,255,255,0.06)"};
    border: 1px solid {"rgba(39,39,103,0.10)" if is_light else "rgba(255,255,255,0.10)"};
    border-radius: 18px;
}}
#ModeLockedHint {{
    color: {t.text};
    font-size: 13px;
    font-weight: 600;
    line-height: 1.5;
    padding: 0;
}}
#ModeLockedLogo {{
    background: transparent;
    font-size: 28px;
    font-weight: 900;
    color: {DEXIA_BLUE};
}}
#VoicePulseIndicator {{
    background: transparent;
    border: none;
}}
"""
