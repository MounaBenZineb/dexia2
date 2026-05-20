"""Fenêtre principale DeXia — disposition type studio robot (clair, barre marine, rail gauche)."""

from __future__ import annotations

import copy
import math
import os
import signal
import time
import subprocess
import threading
from pathlib import Path
from typing import Any, Optional

from PySide6.QtCore import QEvent, QObject, QEasingCurve, QPropertyAnimation, QTimer, Qt, Signal
from PySide6.QtGui import (
    QColor,
    QImage,
    QLinearGradient,
    QGuiApplication,
    QIcon,
    QKeySequence,
    QPainter,
    QPen,
    QPixmap,
    QRadialGradient,
    QShortcut,
)
from PySide6.QtWidgets import (
    QButtonGroup,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGraphicsBlurEffect,
    QGraphicsDropShadowEffect,
    QGraphicsOpacityEffect,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QLineEdit,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QStackedWidget,
    QStatusBar,
    QVBoxLayout,
    QWidget,
)

from dexia_robot_interface.robot.kinematics import (
    end_effector_pose_from_resolved_urdf,
    rotation_matrix_to_rpy,
    simple_6dof_forward_kinematics,
)
from dexia_robot_interface.robot.program_xml import program_list_from_xml, program_list_to_xml
from dexia_robot_interface.robot.intelligent_joint_command import parse_voice_robot_text_command
from dexia_robot_interface.robot.robot_controller import DexiaRobotController
from dexia_robot_interface.robot.serial_comm import SerialArduinoBridge
from dexia_robot_interface.robot.trajectory_manager import (
    execute_program,
    load_program_json,
    normalize_program,
    save_program_json,
)
from dexia_robot_interface.vision.usb_camera import capture_env_settings, open_usb_capture
from dexia_robot_interface.robot.urdf_paths import resolve_ros_workspace_root
from dexia_robot_interface.ui.arm_mode_bar import ArmControlMode, ArmModeSelectorBar, ModeLockedOverlay
from dexia_robot_interface.ui.control_panel import ControlPanel
from dexia_robot_interface.ui.left_nav_rail import LeftNavRail
from dexia_robot_interface.ui.robot_viewer import RobotViewerPanel
from dexia_robot_interface.ui.tracking_panel import TrackingHandPanel
from dexia_robot_interface.ui.theme import (
    LOGO_PATH,
    THEME_LIGHT,
    dexia_app_stylesheet,
    persist_theme_mode,
    saved_theme_mode,
)
from dexia_robot_interface.ui.login_dialog import LoginPage
from dexia_robot_interface.ui.top_toolbar import TopToolbar
from dexia_robot_interface.ui.user_settings_panel import UserSettingsDialog
from dexia_robot_interface.ui.workspace_monitor_splitter import WorkspaceMonitorSplitter
from dexia_robot_interface.ui.widgets_modern import ModernCard, StatusChip


def _short_step_label(step: dict[str, Any]) -> str:
    """Libellé court pour le suivi d’exécution (thread → UI via signal)."""
    a = step.get("action")
    if a:
        labels = {
            "set_joint_deg": "joint °",
            "read_joints": "lire joints",
            "pick_object": "prendre l’objet",
            "place_object": "déposer l’objet",
            "add_sim_cylinder_blue": "cylindre bleu",
            "add_sim_cube_red": "cube rouge",
            "add_sim_sphere_green": "sphère verte",
            "add_sim_custom": "objet simu",
        }
        return str(labels.get(str(a), a))
    t = step.get("type")
    return str(t) if t else "?"


def _dexia_windowed_mode() -> bool:
    return os.environ.get("DEXIA_WINDOWED", "").strip().lower() in {"1", "true", "yes", "on"}


def _dexia_lock_logo_path() -> Path:
    env = os.environ.get("DEXIA_LOCK_LOGO", "").strip()
    if env:
        return Path(env)
    from dexia_robot_interface.robot.urdf_paths import dexia_repo_root

    lock = dexia_repo_root() / "image" / "DEXIA2.jpeg"
    if lock.is_file():
        return lock
    here = Path(__file__).resolve()
    for depth in range(4, 14):
        try:
            candidate = here.parents[depth] / "image" / "DEXIA2.jpeg"
        except IndexError:
            break
        if candidate.is_file():
            return candidate
    return lock


def _dexia_window_icon_path() -> Optional[Path]:
    """Icône application / fenêtre (PNG). ``DEXIA_WINDOW_ICON`` ou ``LOGO_PATH`` du thème."""
    env = os.environ.get("DEXIA_WINDOW_ICON", "").strip()
    if env:
        p = Path(env).expanduser()
        if p.is_file():
            return p
    if LOGO_PATH.is_file():
        return LOGO_PATH
    return None


DEXIA_STYLE_QSS = """
QMainWindow, QWidget {
    background-color: #FDFFFC;
    color: #212121;
    font-family: "Segoe UI", "Inter", "Montserrat", "Poppins", sans-serif;
    font-size: 13px;
}
#TopToolbar {
    background-color: #272767;
    border: none;
    border-bottom: 1px solid rgba(255, 206, 10, 0.35);
    min-height: 40px;
    /* Texte clair par défaut (sinon QWidget global #212121 rend le nom invisible) */
    color: #FDFFFC;
}
/* QLabel sans fond explicite héritait du porcelain (#FDFFFC) → « bloc blanc » au milieu de la barre */
#TopToolbar QLabel {
    background-color: transparent;
}
#MainToolBar {
    background-color: #272767;
    border: none;
    spacing: 0;
    padding: 0;
}
#BrandBlock {
    background-color: transparent;
    color: #FDFFFC;
}
/* Spécificité élevée : le sélecteur QWidget { color: #212121 } ne doit pas gagner */
#TopToolbar QLabel#BrandWordmark {
    color: #FDFFFC;
    font-size: 15px;
    font-weight: 800;
    letter-spacing: 0.5px;
}
#TopToolbar QLabel#BrandTagline {
    color: #FFCE0A;
    font-size: 12px;
    font-weight: 600;
    letter-spacing: 0.5px;
}
/* Évite le fond porcelain du QWidget global sur les radios (bloc blanc au centre) */
#TopToolbar QRadioButton {
    background-color: transparent;
}
#ToolbarSep {
    background-color: rgba(255, 255, 255, 0.14);
    border: none;
    border-radius: 1px;
}
#BrandLogo {
    background-color: transparent;
    color: #FDFFFC;
    font-size: 14px;
    font-weight: 800;
    letter-spacing: 2px;
    padding: 0 2px 0 0;
}
#ToolbarHintLabel {
    background-color: transparent;
    color: rgba(253, 255, 252, 0.55);
    font-size: 9px;
    font-weight: 600;
    letter-spacing: 0.3px;
}
/* Menus déroulants RAD / EN / connexion */
#ToolbarMenuBtn {
    background-color: rgba(0, 0, 0, 0.2);
    color: rgba(253, 255, 252, 0.92);
    border: 1px solid rgba(255, 255, 255, 0.14);
    border-radius: 10px;
    padding: 4px 10px;
    font-weight: 700;
    font-size: 9px;
    letter-spacing: 0.4px;
    min-height: 22px;
    max-height: 26px;
}
#ToolbarMenuBtn::menu-indicator {
    width: 10px;
    subcontrol-origin: padding;
    subcontrol-position: center right;
    right: 4px;
}
#ToolbarMenuBtn:hover {
    border-color: rgba(255, 206, 10, 0.45);
    background-color: rgba(0, 0, 0, 0.28);
}
#ConnStatusMenuBtn {
    background-color: rgba(253, 255, 252, 0.1);
    color: rgba(253, 255, 252, 0.72);
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 10px;
    padding: 4px 10px;
    font-weight: 600;
    font-size: 9px;
    min-height: 22px;
    max-height: 26px;
    text-align: left;
}
#ConnStatusMenuBtn[state="on"] {
    color: #FFCE0A;
    background-color: rgba(255, 206, 10, 0.12);
    border-color: rgba(255, 206, 10, 0.45);
    font-weight: 700;
}
#ConnStatusMenuBtn:hover {
    border-color: rgba(255, 206, 10, 0.35);
}
QMenu#ToolbarDropdownMenu {
    background-color: #FDFFFC;
    color: #212121;
    border: 1px solid #c8c6d4;
    border-radius: 8px;
    padding: 6px 0;
}
QMenu#ToolbarDropdownMenu::item {
    padding: 8px 22px 8px 18px;
    min-width: 160px;
}
QMenu#ToolbarDropdownMenu::item:selected {
    background-color: #fffbeb;
    color: #272767;
}
QMenu#ToolbarDropdownMenu::item:disabled {
    color: #666666;
    background-color: #f5f5f5;
}
QMenu#ToolbarDropdownMenu::separator {
    height: 1px;
    background: #e4e2ec;
    margin: 4px 10px;
}
#ToolModeBar {
    background-color: rgba(0, 0, 0, 0.28);
    border: 1px solid rgba(255, 255, 255, 0.15);
    border-radius: 12px;
}
#StudioFileBtn {
    background-color: rgba(52, 56, 116, 0.85);
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 13px;
    font-weight: 700;
    font-size: 9px;
    letter-spacing: 0.5px;
    padding: 0 10px;
    min-height: 24px;
    max-height: 28px;
}
#StudioFileBtn:hover {
    background-color: rgba(61, 66, 120, 0.95);
    border-color: rgba(255, 206, 10, 0.55);
}
#StudioUndoBtn, #StudioRedoBtn {
    background-color: rgba(0, 0, 0, 0.15);
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.2);
    border-radius: 15px;
    font-size: 13px;
    font-weight: 700;
    min-width: 30px;
    max-width: 30px;
    min-height: 30px;
    max-height: 30px;
    padding: 0;
}
#StudioUndoBtn:hover, #StudioRedoBtn:hover {
    background-color: rgba(255, 255, 255, 0.08);
    border-color: rgba(255, 206, 10, 0.55);
}
#StudioUndoBtn:disabled, #StudioRedoBtn:disabled {
    color: rgba(253, 255, 252, 0.28);
    border-color: rgba(255, 255, 255, 0.08);
}
#StudioPlayBtn {
    background-color: #2e7d32;
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 15px;
    font-size: 11px;
    min-width: 30px;
    max-width: 30px;
    min-height: 30px;
    max-height: 30px;
    padding: 0;
}
#StudioPlayBtn:hover { background-color: #388e3c; }
#StudioStopBtn {
    background-color: #b71c1c;
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 15px;
    font-size: 10px;
    min-width: 30px;
    max-width: 30px;
    min-height: 30px;
    max-height: 30px;
    padding: 0;
}
#StudioStopBtn:hover { background-color: #c62828; }
#StudioHelpBtn {
    background-color: rgba(52, 56, 116, 0.85);
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 13px;
    font-weight: 700;
    font-size: 11px;
    min-width: 26px;
    max-width: 26px;
    min-height: 26px;
    max-height: 26px;
    padding: 0;
}
#StudioHelpBtn:hover {
    background-color: rgba(61, 66, 120, 0.95);
    border-color: rgba(255, 206, 10, 0.55);
}
#StudioAddPositionBtn {
    background-color: rgba(52, 56, 116, 0.95);
    color: #FDFFFC;
    border: 1px solid rgba(255, 206, 10, 0.55);
    border-radius: 13px;
    font-weight: 700;
    font-size: 9px;
    letter-spacing: 0.5px;
    padding: 0 14px;
    min-height: 26px;
    max-height: 30px;
}
#StudioAddPositionBtn:hover {
    background-color: #343874;
    border-color: #FFCE0A;
}
/* Boutons fenêtre (réduire / agrandir / fermer) — pastilles type OS */
#WindowChromeMinBtn, #WindowChromeMaxBtn, #WindowChromeCloseBtn {
    background-color: rgba(255, 255, 255, 0.2);
    color: rgba(30, 30, 35, 0.92);
    border: none;
    border-radius: 14px;
    font-size: 13px;
    font-weight: 600;
    padding: 0;
    min-width: 28px;
    max-width: 28px;
    min-height: 28px;
    max-height: 28px;
}
#WindowChromeMinBtn:hover, #WindowChromeMaxBtn:hover {
    background-color: rgba(255, 255, 255, 0.32);
    color: #111118;
}
#WindowChromeCloseBtn:hover {
    background-color: #e81123;
    color: #FDFFFC;
}
#StudioRadio {
    color: rgba(253, 255, 252, 0.92);
    font-size: 10px;
    font-weight: 600;
    spacing: 4px;
    background-color: transparent;
    border: none;
    padding: 4px 8px;
}
#TopToolbar QRadioButton#StudioRadio {
    background-color: transparent;
}
#ToolModeBar QRadioButton#StudioRadio {
    background-color: transparent;
}
QRadioButton#StudioRadio::indicator {
    width: 11px;
    height: 11px;
    border-radius: 5px;
    border: 1px solid rgba(255, 255, 255, 0.35);
    background: transparent;
}
QRadioButton#StudioRadio::indicator:checked {
    background-color: #FFCE0A;
    border-color: #FFCE0A;
}
QRadioButton#StudioRadio::indicator:hover {
    border-color: rgba(255, 206, 10, 0.55);
}
#WorkspaceMiniBtn {
    background-color: #FDFFFC;
    border: 2px solid #272767;
    border-radius: 20px;
    color: #272767;
    font-weight: 700;
    font-size: 15px;
}
#WorkspaceMiniBtn:hover { background-color: #fffbeb; border-color: #FFCE0A; }
#WorkspaceTrashBtn {
    background-color: #FDFFFC;
    border: 2px solid #c62828;
    border-radius: 22px;
    font-size: 20px;
}
#WorkspaceTrashBtn:hover { background-color: #ffebee; }
#BlockWorkspaceScroll {
    background-color: transparent;
    border: none;
}
#BlockWorkspaceScroll QScrollBar:vertical {
    width: 11px;
    background: #f0eef8;
}
#BlockWorkspaceScroll QScrollBar::handle:vertical {
    background: #a8a4c0;
    min-height: 36px;
    border-radius: 5px;
}
#BlockWorkspaceScroll QScrollBar::handle:vertical:hover {
    background: #272767;
}
#BlockWorkspaceScroll QScrollBar:horizontal {
    height: 11px;
    background: #f0eef8;
}
#BlockWorkspaceScroll QScrollBar::handle:horizontal {
    background: #a8a4c0;
    border-radius: 5px;
}
#BlockWorkspaceScroll QScrollBar::handle:horizontal:hover {
    background: #272767;
}
#BrandSub {
    color: #FFCE0A;
    font-size: 13px;
    font-weight: 600;
}
#HeaderSecondaryBtn {
    background-color: #343874;
    color: #FDFFFC;
    border: 1px solid #4a4d8f;
    border-radius: 8px;
    padding: 8px 14px;
    font-size: 11px;
    font-weight: 600;
}
#HeaderSecondaryBtn:hover { background-color: #3d4278; border-color: #FFCE0A; }
QPushButton {
    background-color: #272767;
    color: #FDFFFC;
    border: 1px solid #343874;
    border-radius: 8px;
    padding: 6px 12px;
    font-weight: 600;
}
QPushButton:hover { background-color: #343874; }
#RunButton {
    background-color: #2e7d32;
    border-color: #388e3c;
}
#RunButton:hover { background-color: #388e3c; }
#EStopButton {
    background-color: #b71c1c;
    color: #FDFFFC;
    border: 1px solid rgba(255, 255, 255, 0.12);
    border-radius: 13px;
    font-weight: 800;
    font-size: 9px;
    letter-spacing: 0.3px;
    min-height: 24px;
    max-height: 28px;
    padding: 0 6px;
}
#EStopButton:hover { background-color: #c62828; }
#HeaderBadge {
    background-color: rgba(0, 0, 0, 0.2);
    color: rgba(253, 255, 252, 0.92);
    padding: 3px 8px;
    border-radius: 10px;
    font-weight: 700;
    font-size: 9px;
    letter-spacing: 0.4px;
    border: 1px solid rgba(255, 255, 255, 0.14);
}
#ConnStatusPill {
    background-color: rgba(253, 255, 252, 0.1);
    color: rgba(253, 255, 252, 0.72);
    border-radius: 10px;
    padding: 4px 10px;
    font-weight: 600;
    font-size: 9px;
    border: 1px solid rgba(255, 255, 255, 0.12);
}
#ConnStatusPill[state="on"] {
    color: #FFCE0A;
    background-color: rgba(255, 206, 10, 0.12);
    border-color: rgba(255, 206, 10, 0.45);
    font-weight: 700;
}
#LeftNavRail {
    background-color: #1f2435;
    border-right: 1px solid #2e3351;
}
#NavIconButton {
    background-color: transparent;
    border: none;
    border-radius: 14px;
    border-left: 4px solid transparent;
    font-size: 18px;
    color: #c8cde8;
    min-width: 44px;
    min-height: 44px;
}
#NavIconButton:hover {
    background-color: rgba(255, 255, 255, 0.06);
}
#NavIconButton:checked {
    background-color: #272767;
    color: #FDFFFC;
    border-left: 4px solid #FFCE0A;
}
#ControlPanel, #RobotViewerPanel {
    background-color: #ffffff;
    border: 1px solid #d6d8e3;
    border-radius: 18px;
    padding: 0;
}
QGroupBox {
    background-color: #ffffff;
    border: 1px solid #d6d8e3;
    border-radius: 14px;
    margin-top: 14px;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 16px;
    top: 0px;
    padding: 0 8px;
    color: #272767;
    font-weight: 700;
}
#FabriSubCard {
    background-color: #f8f8fd;
    border: 1px solid #d9dcef;
    border-radius: 14px;
    padding: 14px;
    margin-top: 8px;
    color: #202637;
}
#FabriOutlineBtn {
    background-color: #ffffff;
    color: #272767;
    border: 1px solid #bfc5d6;
    border-radius: 10px;
    padding: 10px 14px;
    min-height: 36px;
    font-weight: 700;
}
#FabriOutlineBtn:hover {
    background-color: #eef0f8;
    border-color: #a9afc9;
}
#FabriBlackBtn {
    background-color: #272767;
    color: #FDFFFC;
    border: none;
    border-radius: 12px;
    padding: 10px 16px;
    min-height: 40px;
    font-weight: 700;
}
#FabriBlackBtn:hover { background-color: #323d73; }
#SerialLinkHint {
    color: #146c22;
    font-size: 11px;
    font-weight: 600;
    padding: 8px 0 2px 0;
}
#ViewerConnectionStrip {
    background-color: rgba(46, 125, 50, 0.12);
    border: 1px solid rgba(46, 125, 50, 0.35);
    border-radius: 12px;
}
#ViewerConnectionStripText {
    color: #1b5e20;
    font-size: 11px;
    font-weight: 700;
}
#ViewerCard {
    background-color: #ffffff;
    border: 1px solid #d6d8e3;
    border-radius: 18px;
    padding: 16px;
}
#ViewerFooterCard {
    background-color: #ffffff;
    border: 1px solid #d6d8e3;
    border-radius: 14px;
    padding: 14px;
    margin-top: 14px;
}
#ViewerTabs QTabBar::tab {
    padding: 10px 16px;
    min-height: 38px;
}
#DexiaCard {
    background-color: #FDFFFC;
    border: 1px solid #c8c6d4;
    border-radius: 10px;
    margin-top: 8px;
    padding-top: 12px;
    font-weight: 700;
    font-size: 12px;
    color: #212121;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
}
#DexiaPlaceholderPage {
    background-color: #FDFFFC;
}
#ControlPanel, #RobotViewerPanel {
    background-color: transparent;
    border: none;
}
#ViewerConnectionStrip {
    background-color: rgba(46, 125, 50, 0.11);
    border: 1px solid rgba(46, 125, 50, 0.42);
    border-radius: 8px;
}
#ViewerConnectionStripText {
    color: #1b5e20;
    font-size: 11px;
    font-weight: 600;
}
#SerialLinkHint {
    color: #1b5e20;
    font-size: 11px;
    font-weight: 600;
    padding: 6px 0 2px 0;
}
#RobotViewerPanel {
    background-color: #FDFFFC;
    border: 1px solid #d0d2d8;
    border-radius: 16px;
    padding: 10px;
}
#ViewerCard {
    background-color: #ffffff;
    border: 1px solid #d0d2d8;
    border-radius: 16px;
    padding: 12px;
}
#ViewerActionBtn {
    background-color: #272767;
    color: #FDFFFC;
    border: 1px solid #343874;
    border-radius: 10px;
    min-height: 36px;
    font-weight: 700;
    padding: 8px 14px;
}
#ViewerActionBtn:hover {
    background-color: #343874;
}
#ViewerResetBtn {
    background-color: #ffffff;
    color: #272767;
    border: 1px solid #c8c6d4;
    border-radius: 10px;
    min-height: 36px;
    font-weight: 700;
    padding: 8px 14px;
}
#ViewerResetBtn:hover {
    background-color: #f5f5f5;
}
#RobotTelemetryCard {
    background-color: #ffffff;
    border: 1px solid #c8c6d4;
    border-radius: 14px;
    padding: 14px;
    margin-top: 10px;
}
#ViewerFooterCard {
    background-color: #ffffff;
    border: 1px solid #c8c6d4;
    border-radius: 14px;
    padding: 12px 14px;
    margin-top: 12px;
}
#BlockProgrammingPanel {
    background-color: #e8ebf0;
}
#BlockToolboxBar {
    background-color: #151a2e;
}
#BlockFlyoutPanel {
    background-color: #1a1f3a;
    border: none;
}
#BlockProgrammingPanel #BlockPaletteFrame {
    background-color: transparent;
    border-right: 1px solid #2e3a55;
}
#BlockFlyoutCloseBtn {
    background-color: rgba(255, 255, 255, 0.08);
    color: #e8eaf0;
    border: 1px solid rgba(255, 255, 255, 0.18);
    border-radius: 6px;
    font-size: 16px;
    font-weight: 700;
}
#BlockFlyoutCloseBtn:hover {
    background-color: rgba(255, 206, 10, 0.18);
    border-color: #FFCE0A;
    color: #FFCE0A;
}
#WorkspaceMonitorSplitter::handle {
    background-color: #252b3f;
}
#WorkspaceMonitorSplitterHandle {
    background-color: #2a3148;
    border-left: 1px solid #3d445a;
    border-right: 1px solid #12151f;
}
#WorkspaceMonitorSplitterGrip {
    color: #9aa3bc;
    font-size: 11px;
    font-weight: 800;
}
#ControlPanel {
    background-color: #FDFFFC;
}
/* Panneau commande bras — charte DEXIA */
#FabriArmSurface {
    background-color: #FDFFFC;
    border: 1px solid #272767;
    border-radius: 12px;
}
#FabriBrandTitle {
    font-size: 18px;
    font-weight: 800;
    color: #272767;
    letter-spacing: 4px;
}
#FabriArmSubtitle {
    font-size: 13px;
    font-weight: 700;
    color: #272767;
    letter-spacing: 2px;
}
#FabriJointLabel {
    color: #212121;
    font-weight: 600;
    font-size: 12px;
}
#FabriJointSlider::groove:horizontal {
    height: 18px;
    background: #e4e2ec;
    border-radius: 9px;
}
#FabriJointSlider::sub-page:horizontal {
    background: #272767;
    border-radius: 9px;
}
#FabriJointSlider::add-page:horizontal {
    background: #e4e2ec;
    border-radius: 9px;
}
#FabriJointSlider::handle:horizontal {
    width: 22px;
    height: 22px;
    margin: -3px 0;
    background: #FFCE0A;
    border: 2px solid #272767;
    border-radius: 11px;
}
#FabriValuePill {
    background-color: #272767;
    color: #FDFFFC;
    border-radius: 8px;
    font-weight: 700;
    font-size: 13px;
}
#FabriBlackBtn {
    background-color: #272767;
    color: #FDFFFC;
    border: none;
    border-radius: 8px;
    font-weight: 700;
    font-size: 11px;
    letter-spacing: 0.5px;
}
#FabriBlackBtn:hover { background-color: #343874; }
#FabriOutlineBtn {
    background-color: #FDFFFC;
    color: #272767;
    border: 2px solid #272767;
    border-radius: 8px;
    font-weight: 700;
    font-size: 11px;
}
#FabriOutlineBtn:hover { background-color: #fffef5; border-color: #FFCE0A; color: #212121; }
#FabriTabs::pane {
    border: 1px solid #c8c6d4;
    border-radius: 8px;
    background: #FDFFFC;
    top: -1px;
}
#FabriTabs QTabBar::tab {
    background: #f0eef8;
    color: #272767;
    padding: 8px 18px;
    margin-right: 2px;
    border: 1px solid #c8c6d4;
    border-bottom: none;
    border-top-left-radius: 8px;
    border-top-right-radius: 8px;
    font-weight: 600;
}
#FabriTabs QTabBar::tab:selected {
    background: #FDFFFC;
    border-bottom: 3px solid #FFCE0A;
    font-weight: 700;
    color: #212121;
}
#FabriSubCard {
    background-color: #FDFFFC;
    border: 1px solid #c8c6d4;
    border-radius: 10px;
    margin-top: 8px;
    padding-top: 10px;
    font-weight: 700;
    font-size: 11px;
    color: #272767;
}
#FabriCombo {
    background-color: #FDFFFC;
    border: 1px solid #272767;
    border-radius: 8px;
    padding: 4px 8px;
    min-height: 28px;
}
#FabriFreeToggle {
    background-color: #FDFFFC;
    color: #212121;
    border: 2px solid #272767;
    border-radius: 10px;
    padding: 10px;
    font-weight: 600;
}
#FabriFreeToggle:checked {
    background-color: #fffbeb;
    border-color: #FFCE0A;
    color: #272767;
}
#BlockCategoryList {
    background-color: #151a2e;
    border: 1px solid #2e3351;
    border-radius: 6px;
    outline: none;
    font-size: 10px;
}
#BlockCategoryList::item {
    padding: 7px 6px 7px 4px;
    min-height: 28px;
    border-radius: 4px;
    color: #dce0ee;
}
#BlockCategoryList::item:hover {
    background-color: rgba(255, 255, 255, 0.06);
}
#BlockCategoryList::item:selected {
    background-color: #272767;
    color: #FDFFFC;
    font-weight: 600;
    border-left: 3px solid #FFCE0A;
}
#BlockPaletteFrame {
    background-color: transparent;
    border: none;
}
#PaletteTitle {
    font-weight: 800;
    font-size: 11px;
    color: #e8eaf0;
    letter-spacing: 2px;
}
#PaletteHintText {
    color: #8b93a8;
    font-size: 10px;
}
#DocSectionTitle {
    font-weight: 700;
    font-size: 11px;
    color: #a8b0c8;
    margin-top: 4px;
}
#CategoryDocBrowser {
    background-color: #0f1324;
    border: 1px solid #2e3a55;
    border-radius: 6px;
    padding: 6px;
    font-size: 11px;
    color: #c5c9d8;
}
#CategoryDocBrowser a {
    color: #FFCE0A;
    font-weight: 600;
}
#BlockPaletteList {
    background-color: #12182c;
    border: 1px solid #2e3a55;
    border-radius: 6px;
    padding: 4px;
}
#WorkspaceTitle {
    font-weight: 700;
    font-size: 13px;
    color: #272767;
    letter-spacing: 1px;
    margin-bottom: 4px;
}
#DotGridWorkspace {
    border: 1px solid #cfd8dc;
    border-radius: 8px;
    background-color: #eceff1;
}
#QuickBlockBtn {
    background-color: #272767;
    color: #FDFFFC;
    border: 1px solid #343874;
    border-radius: 8px;
    font-size: 11px;
    font-weight: 600;
    padding: 6px 8px;
}
#QuickBlockBtn:hover { background-color: #343874; border-color: #FFCE0A; }
/* Fond des blocs dessiné en code (forme puzzle) — widgets par-dessus */
#BlockEditor, #LoopBlockEditor, #LoopVariantEditor, #FunctionCreateEditor,
#LogicIfBlockEditor, #LogicTryBlockEditor {
    background: transparent;
    border: none;
    margin: 4px 2px;
}
/* Pas de font-size fixe ici — le zoom workspace (setFont) doit s'appliquer */
#BlockEditor QLabel#BlockTitle, #LoopBlockEditor QLabel#BlockTitle,
#LoopVariantEditor QLabel#BlockTitle, #FunctionCreateEditor QLabel#BlockTitle,
#LogicIfBlockEditor QLabel#BlockTitle, #LogicTryBlockEditor QLabel#BlockTitle {
    font-weight: 700;
    color: #ffffff;
}
#BlockEditor QLabel#BlockInnerLabel, #LoopBlockEditor QLabel#BlockInnerLabel,
#LoopVariantEditor QLabel#BlockInnerLabel, #FunctionCreateEditor QLabel#BlockInnerLabel,
#LogicIfBlockEditor QLabel#BlockInnerLabel, #LogicTryBlockEditor QLabel#BlockInnerLabel {
    color: rgba(255,255,255,0.95);
}
#BlockEditor QDoubleSpinBox#BlockSpin, #BlockEditor QSpinBox#BlockSpin, #BlockEditor QComboBox#BlockCombo, #BlockEditor QLineEdit#BlockLineEdit,
#LoopBlockEditor QDoubleSpinBox#BlockSpin, #LoopBlockEditor QSpinBox#BlockSpin, #LoopBlockEditor QComboBox#BlockCombo, #LoopBlockEditor QLineEdit#BlockLineEdit,
#LoopVariantEditor QDoubleSpinBox#BlockSpin, #LoopVariantEditor QSpinBox#BlockSpin, #LoopVariantEditor QComboBox#BlockCombo, #LoopVariantEditor QLineEdit#BlockLineEdit,
#FunctionCreateEditor QDoubleSpinBox#BlockSpin, #FunctionCreateEditor QSpinBox#BlockSpin, #FunctionCreateEditor QComboBox#BlockCombo, #FunctionCreateEditor QLineEdit#BlockLineEdit,
#LogicIfBlockEditor QDoubleSpinBox#BlockSpin, #LogicIfBlockEditor QSpinBox#BlockSpin, #LogicIfBlockEditor QComboBox#BlockCombo, #LogicIfBlockEditor QLineEdit#BlockLineEdit,
#LogicTryBlockEditor QDoubleSpinBox#BlockSpin, #LogicTryBlockEditor QSpinBox#BlockSpin, #LogicTryBlockEditor QComboBox#BlockCombo, #LogicTryBlockEditor QLineEdit#BlockLineEdit {
    background-color: #ffffff;
    color: #1a1a1a;
    border: 1px solid rgba(0,0,0,0.2);
    border-radius: 6px;
    padding: 5px 8px;
    min-height: 22px;
    font-weight: 600;
}
#ArmTabs::pane {
    border: 1px solid #d0d2d8;
    background: #ffffff;
    border-radius: 4px;
    top: -1px;
}
QTabBar::tab {
    background: #e0e2e8;
    padding: 8px 20px;
    margin-right: 2px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
}
QTabBar::tab:selected {
    background: #ffffff;
    font-weight: 600;
}
#AxisLabel { min-width: 52px; color: #444; }
#ArmBtnNeutral {
    background-color: #f0f2f6;
    color: #1a1a1a;
    border: 1px solid #c5c8d0;
}
#ArmBtnMove {
    background-color: #e8f5e9;
    color: #1b5e20;
    border: 1px solid #81c784;
    font-weight: 700;
}
#ArmBtnCancel {
    background-color: #ffffff;
    color: #c62828;
    border: 1px solid #ef9a9a;
    font-weight: 700;
}
#SmallActionBtn {
    padding: 6px 16px;
    font-size: 12px;
}
#ToolStatus { color: #666; font-style: italic; }
#FreeMotionToggle {
    background-color: #fff8e1;
    color: #5d4037;
    border: 1px solid #ffe082;
}
#RvizViewport {
    background-color: #0f1116;
    border: 1px solid rgba(67, 73, 122, 0.35);
    border-radius: 12px;
}
#CalibBanner {
    background-color: #FFCE0A;
    color: #212121;
    font-weight: 700;
    padding: 8px;
    border-radius: 10px;
    margin-bottom: 10px;
}
#ViewerTabs::pane { border: 1px solid #c8c6d4; background: #FDFFFC; border-radius: 14px; margin-top: 4px; }
#ViewerTabs QTabBar::tab {
    background: #f5f5f7;
    color: #272767;
    padding: 10px 18px;
    font-weight: 700;
    border-top-left-radius: 12px;
    border-top-right-radius: 12px;
    margin-right: 2px;
}
#ViewerTabs QTabBar::tab:selected {
    background: #ffffff;
    border-bottom: 3px solid #FFCE0A;
}
#ViewerTabs QTabBar::tab:hover {
    background: #eef0f5;
}
#ViewerActionBtn {
    background-color: #272767;
    color: #FDFFFC;
    border: 1px solid #343874;
    border-radius: 10px;
    min-height: 38px;
    font-weight: 700;
    padding: 10px 18px;
}
#ViewerActionBtn:hover {
    background-color: #343874;
}
#ViewerResetBtn {
    background-color: #ffffff;
    color: #272767;
    border: 1px solid #c8c6d4;
    border-radius: 10px;
    min-height: 38px;
    font-weight: 700;
    padding: 10px 18px;
}
#ViewerResetBtn:hover {
    background-color: #f5f5f5;
}
#LearnModeBtn {
    background-color: #ffffff;
    color: #1a1a1a;
    border: 2px solid #c5c8d0;
    padding: 10px 20px;
    font-weight: 600;
}
#LearnModeBtn:checked {
    background-color: #fffbeb;
    border-color: #FFCE0A;
}
#BigStopBtn {
    background-color: #d32f2f;
    color: #ffffff;
    font-weight: 800;
    font-size: 14px;
    min-width: 120px;
    min-height: 40px;
    border: none;
    border-radius: 4px;
}
#BigStopBtn:hover { background-color: #e53935; }
#SavePoseBtn {
    background-color: #272767;
    color: #FDFFFC;
    font-weight: 700;
    font-size: 14px;
    border-radius: 8px;
    border: 2px solid #FFCE0A;
}
#SavePoseBtn:hover { background-color: #343874; }
#BlockTitle { font-weight: 600; }
QListWidget {
    background-color: #ffffff;
    border: 1px solid #d0d2d8;
    border-radius: 4px;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox {
    background-color: #ffffff;
    border: 1px solid #c5c8d0;
    border-radius: 3px;
    padding: 4px;
}
QStatusBar {
    background-color: #f5f4fa;
    color: #272767;
    border-top: 2px solid #FFCE0A;
    font-weight: 500;
}
QScrollBar:vertical {
    background: #f0eef8;
    width: 10px;
}
QScrollBar::handle:vertical {
    background: #a8a4c0;
    min-height: 24px;
    border-radius: 4px;
}
QScrollBar::handle:vertical:hover {
    background: #272767;
}
/* Monitor dominant + flatter Niryo-like spacing */
#RobotViewerPanel {
    padding: 0;
    border-radius: 10px;
}
#ViewerCard {
    border-radius: 8px;
    padding: 2px;
}
#ViewerTabs::pane {
    border-radius: 8px;
    margin-top: 0px;
    border: 1px solid #d6d8e3;
}
#ViewerTabs QTabBar::tab {
    padding: 6px 10px;
    font-size: 11px;
    min-height: 28px;
}
#RvizViewport {
    border-radius: 6px;
    border: 1px solid rgba(67, 73, 122, 0.25);
}
#Arm3DHost {
    padding: 0;
    margin: 0;
}
#ViewerActionBtn {
    min-height: 30px;
    padding: 4px 8px;
    font-size: 10px;
}
#ViewerZoomBtn {
    min-height: 24px;
    padding: 3px 9px;
    font-size: 10px;
    border-radius: 7px;
}
#LearnModeBtn {
    min-height: 30px;
    padding: 4px 10px;
    font-size: 11px;
}
#BigStopBtn {
    min-height: 32px;
    font-size: 12px;
}
#ViewerResetBtn {
    min-height: 30px;
    padding: 4px 8px;
    font-size: 11px;
}
#AxisLegend {
    font-size: 10px;
}
#RobotTelemetryCard {
    border-radius: 8px;
    padding: 4px;
}
#RobotTelemetryCard QLabel {
    font-size: 10px;
}
#ViewerFooterCard QLabel {
    font-size: 10px;
}
#ViewerFooterCard {
    padding: 4px 6px;
    border-radius: 8px;
}
#MonitorBottomScroll {
    background: transparent;
    border: none;
}
#MonitorBottomScroll QScrollBar:vertical {
    width: 8px;
}

/* --- Premium robotics studio polish --- */
QMainWindow, QWidget {
    background-color: #EEF2F8;
    color: #172033;
    font-family: "Inter", "Segoe UI", "Montserrat", "Poppins", sans-serif;
}
#TopToolbar {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #10152A, stop:0.42 #272767, stop:1 #11182E);
    border-bottom: 1px solid rgba(255, 206, 10, 0.48);
    min-height: 50px;
}
#BrandBlock {
    padding: 2px 10px 2px 4px;
    border-radius: 18px;
    background-color: rgba(255, 255, 255, 0.045);
}
#TopToolbar QLabel#BrandWordmark {
    font-size: 17px;
    letter-spacing: 0.9px;
}
#TopToolbar QLabel#BrandTagline {
    color: #FFCE0A;
    font-size: 11px;
    letter-spacing: 1.4px;
}
#ToolModeBar, #ToolbarMenuBtn, #ConnStatusMenuBtn {
    background-color: rgba(8, 12, 27, 0.48);
    border: 1px solid rgba(255, 255, 255, 0.14);
}
#ToolbarMenuBtn:hover, #ConnStatusMenuBtn:hover {
    background-color: rgba(255, 206, 10, 0.11);
    border-color: rgba(255, 206, 10, 0.62);
}
#StudioPlayBtn {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #25D366, stop:1 #117C42);
    border: 1px solid rgba(255, 255, 255, 0.22);
}
#StudioStopBtn, #EStopButton, #BigStopBtn {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #FF5252, stop:1 #A9111D);
    border: 1px solid rgba(255, 255, 255, 0.18);
}
#LeftNavRail {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
        stop:0 #0D1326, stop:0.52 #161D34, stop:1 #080B17);
    border-right: 1px solid rgba(255, 206, 10, 0.16);
}
#NavIconButton {
    background-color: rgba(255, 255, 255, 0.025);
    border: 1px solid transparent;
    border-left: 3px solid transparent;
    border-radius: 16px;
    color: #DDE5FF;
    margin: 2px 0;
}
#NavIconButton:hover {
    background-color: rgba(255, 206, 10, 0.09);
    border-color: rgba(255, 206, 10, 0.26);
}
#NavIconButton:checked {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 rgba(255, 206, 10, 0.28), stop:1 rgba(39, 39, 103, 0.82));
    color: #FFFFFF;
    border-left: 3px solid #FFCE0A;
    border-top: 1px solid rgba(255, 255, 255, 0.16);
    border-bottom: 1px solid rgba(0, 0, 0, 0.25);
}
#WorkspaceMonitorSplitter::handle,
#WorkspaceMonitorSplitterHandle {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #10172B, stop:0.5 #202846, stop:1 #10172B);
}
#WorkspaceMonitorSplitterGrip {
    color: #FFCE0A;
    font-size: 12px;
}
#ControlPanel, #RobotViewerPanel, #FabriArmSurface, #ViewerCard, #ViewerFooterCard, #RobotTelemetryCard {
    background-color: rgba(255, 255, 255, 0.88);
    border: 1px solid rgba(169, 179, 210, 0.68);
    border-radius: 22px;
}
#FabriArmSurface {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #FFFFFF, stop:0.55 #F7F9FF, stop:1 #EEF3FF);
    border: 1px solid rgba(39, 39, 103, 0.22);
}
#FabriBrandTitle, #FabriArmSubtitle {
    color: #121A35;
}
#FabriKinematicsHint {
    background-color: rgba(39, 39, 103, 0.045);
    border-left: 4px solid #FFCE0A;
    border-radius: 10px;
    padding: 8px 10px;
    color: #4B5568;
}
#FabriJointSlider::groove:horizontal {
    height: 14px;
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #E1E7F5, stop:1 #F8FAFF);
    border: 1px solid rgba(39, 39, 103, 0.1);
    border-radius: 7px;
}
#FabriJointSlider::sub-page:horizontal {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #272767, stop:1 #43B6FF);
    border-radius: 7px;
}
#FabriJointSlider::handle:horizontal {
    width: 24px;
    height: 24px;
    margin: -6px 0;
    background: qradialgradient(cx:0.35, cy:0.30, radius:0.75,
        fx:0.35, fy:0.30, stop:0 #FFF5A8, stop:0.55 #FFCE0A, stop:1 #B88A00);
    border: 2px solid #10152A;
    border-radius: 12px;
}
#FabriValuePill {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #11182E, stop:1 #272767);
    color: #FFCE0A;
    border: 1px solid rgba(255, 206, 10, 0.45);
    border-radius: 12px;
}
#FabriBlackBtn, #ViewerActionBtn, #SavePoseBtn {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #1C2550, stop:1 #272767);
    color: #FFFFFF;
    border: 1px solid rgba(255, 206, 10, 0.24);
    border-radius: 13px;
}
#FabriBlackBtn:hover, #ViewerActionBtn:hover, #SavePoseBtn:hover {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #28357A, stop:1 #3E428C);
    border-color: rgba(255, 206, 10, 0.62);
}
#FabriOutlineBtn, #ViewerResetBtn, #LearnModeBtn, #ViewerZoomBtn {
    background-color: rgba(255, 255, 255, 0.86);
    color: #172033;
    border: 1px solid rgba(39, 39, 103, 0.22);
    border-radius: 13px;
}
#FabriOutlineBtn:hover, #ViewerResetBtn:hover, #LearnModeBtn:hover, #ViewerZoomBtn:hover {
    background-color: #FFF8D8;
    border-color: #FFCE0A;
}
#FabriTabs::pane, #ViewerTabs::pane {
    background-color: rgba(255, 255, 255, 0.78);
    border: 1px solid rgba(169, 179, 210, 0.58);
    border-radius: 16px;
}
#FabriTabs QTabBar::tab, #ViewerTabs QTabBar::tab {
    background-color: rgba(39, 39, 103, 0.07);
    border: 1px solid rgba(39, 39, 103, 0.08);
    border-radius: 12px;
    color: #272767;
    margin: 3px;
}
#FabriTabs QTabBar::tab:selected, #ViewerTabs QTabBar::tab:selected {
    background-color: #FFFFFF;
    color: #11182E;
    border: 1px solid rgba(255, 206, 10, 0.62);
    border-bottom: 3px solid #FFCE0A;
}
#RvizViewport {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #080B12, stop:0.48 #111827, stop:1 #02040A);
    border: 1px solid rgba(255, 206, 10, 0.18);
    border-radius: 18px;
}
#Arm3DHost {
    background-color: rgba(255, 255, 255, 0.025);
    border-radius: 16px;
}
#CalibBanner {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:0,
        stop:0 #FFCE0A, stop:1 #FFE779);
    border: 1px solid rgba(255, 255, 255, 0.34);
    border-radius: 14px;
}
QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QListWidget {
    border-radius: 10px;
    border: 1px solid rgba(39, 39, 103, 0.18);
}
QStatusBar {
    background-color: #10152A;
    color: #EAF0FF;
    border-top: 1px solid rgba(255, 206, 10, 0.54);
}
#DexiaPlaceholderPage {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #EAF0FF, stop:0.42 #F8FAFF, stop:1 #E6ECF8);
}
#HomeHeroCard {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 #0B1022, stop:0.50 #1A2360, stop:1 #06101E);
    border: 1px solid rgba(255, 206, 10, 0.36);
    border-radius: 28px;
}
#HomeHeroBadge {
    color: #FFCE0A;
    background-color: rgba(255, 206, 10, 0.10);
    border: 1px solid rgba(255, 206, 10, 0.35);
    border-radius: 15px;
    padding: 7px 14px;
    font-size: 10px;
    font-weight: 900;
    letter-spacing: 1.8px;
}
#HomeHeroTitle {
    color: #FFFFFF;
    font-size: 42px;
    font-weight: 900;
    letter-spacing: 1.2px;
}
#HomeHeroBody {
    color: rgba(234, 240, 255, 0.82);
    font-size: 15px;
    line-height: 1.35;
}
#HomeMetricCard {
    background-color: rgba(255, 255, 255, 0.08);
    border: 1px solid rgba(255, 255, 255, 0.14);
    border-radius: 18px;
}
#HomeMetricValue {
    color: #FFFFFF;
    font-size: 22px;
    font-weight: 900;
}
#HomeMetricLabel {
    color: #FFCE0A;
    font-size: 10px;
    font-weight: 800;
    letter-spacing: 1.1px;
    text-transform: uppercase;
}
#ControlPanel {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
        stop:0 #FFFFFF, stop:1 #F5F8FF);
}
#RobotViewerPanel {
    background: qlineargradient(x1:0, y1:0, x2:0, y2:1,
        stop:0 #FFFFFF, stop:1 #F2F6FF);
}
#ViewerCard {
    background: qlineargradient(x1:0, y1:0, x2:1, y2:1,
        stop:0 rgba(255,255,255,0.94), stop:1 rgba(241,246,255,0.92));
}
"""


def _placeholder_page(title: str, body: str, cards: list[tuple[str, str]] | None = None) -> QWidget:
    from dexia_robot_interface.ui.theme import dexia_logo_pixmap

    w = QWidget()
    w.setObjectName("DexiaPlaceholderPage")
    v = QVBoxLayout(w)
    v.setContentsMargins(46, 42, 46, 42)
    v.setSpacing(18)

    hero = QFrame()
    hero.setObjectName("HomeHeroCard")
    hero_l = QVBoxLayout(hero)
    hero_l.setContentsMargins(34, 30, 34, 32)
    hero_l.setSpacing(18)

    head = QHBoxLayout()
    head.setSpacing(16)
    pix = dexia_logo_pixmap(52)
    if pix is not None:
        logo = QLabel()
        logo.setPixmap(pix)
        head.addWidget(logo)
    badge = QLabel("ROBOTIC ARM CONTROL STUDIO")
    badge.setObjectName("HomeHeroBadge")
    head.addWidget(badge)
    head.addStretch(1)
    hero_l.addLayout(head)

    t = QLabel(title)
    t.setObjectName("HomeHeroTitle")
    b = QLabel(body)
    b.setObjectName("HomeHeroBody")
    b.setWordWrap(True)
    hero_l.addWidget(t)
    hero_l.addWidget(b)

    stats = QHBoxLayout()
    stats.setSpacing(14)
    for label, value in (cards or [
        ("Axes", "6+G"),
        ("Mode", "MoveIt"),
        ("Vue", "3D Live"),
        ("Flow", "Blocks"),
    ]):
        card = QFrame()
        card.setObjectName("HomeMetricCard")
        cl = QVBoxLayout(card)
        cl.setContentsMargins(16, 12, 16, 12)
        cl.setSpacing(4)
        vv = QLabel(value)
        vv.setObjectName("HomeMetricValue")
        ll = QLabel(label)
        ll.setObjectName("HomeMetricLabel")
        cl.addWidget(vv)
        cl.addWidget(ll)
        stats.addWidget(card)
    hero_l.addLayout(stats)

    v.addWidget(hero, 0, Qt.AlignmentFlag.AlignTop)
    v.addStretch(1)
    return w


def _soft_shadow(widget: QWidget, *, blur: int = 28, y: int = 12, alpha: int = 38) -> None:
    shadow = QGraphicsDropShadowEffect(widget)
    shadow.setBlurRadius(blur)
    shadow.setOffset(0, y)
    shadow.setColor(QColor(5, 8, 24, alpha))
    widget.setGraphicsEffect(shadow)


class _SegmentNavigation(QFrame):
    page_selected = Signal(int)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("SegmentNav")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)
        self._group = QButtonGroup(self)
        self._buttons: dict[int, QPushButton] = {}
        items = [
            (0, "PILOTAGE"),
            (1, "PROGRAMME"),
        ]
        for idx, label in items:
            b = QPushButton(label)
            b.setCheckable(True)
            b.setObjectName("SegmentBtn")
            self._group.addButton(b, idx)
            layout.addWidget(b)
            self._buttons[idx] = b
        self._group.idClicked.connect(self.page_selected.emit)
        self.set_active(0)

    def set_active(self, idx: int) -> None:
        btn = self._buttons.get(idx)
        if btn is None:
            return
        btn.setChecked(True)

    def set_labels(self, labels: dict[int, str]) -> None:
        """Met a jour les textes des boutons sans changer leur comportement."""
        for idx, text in labels.items():
            btn = self._buttons.get(idx)
            if btn is not None:
                btn.setText(text)


class VoiceAgentCanvas(QWidget):
    """Animation native PySide6 style agent vocal (listening ↔ speaking)."""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("VoiceAgentCanvas")
        self.setMinimumHeight(360)
        self._phase = 0.0
        self._phase2 = 0.0
        self._phase_speed = 0.018
        self._target_phase_speed = 0.018
        self._energy = 0.10
        self._target_energy = 0.10
        self._motion = 0.08
        self._target_motion = 0.08
        self._voice_state = "listening"
        self._tick = QTimer(self)
        self._tick.setInterval(33)
        self._tick.timeout.connect(self._on_tick)
        self._tick.start()

    def set_voice_state(self, state: str) -> None:
        s = str(state).strip().lower()
        if s not in {"listening", "speaking"}:
            s = "listening"
        self._voice_state = s
        if s == "speaking":
            self._target_energy = 0.96
            self._target_motion = 1.0
            self._target_phase_speed = 0.070
        else:
            # Ecoute: rendu calme / quasi statique.
            self._target_energy = 0.12
            self._target_motion = 0.10
            self._target_phase_speed = 0.020

    def _on_tick(self) -> None:
        # Lissage global pour transition fluide listening <-> speaking.
        self._phase_speed += (self._target_phase_speed - self._phase_speed) * 0.12
        self._energy += (self._target_energy - self._energy) * 0.12
        self._motion += (self._target_motion - self._motion) * 0.12
        self._phase = (self._phase + self._phase_speed) % (2.0 * math.pi)
        self._phase2 = (self._phase2 + self._phase_speed * 0.38) % (2.0 * math.pi)
        self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        del event
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        # Fond premium (degrade spatial)
        bg = QLinearGradient(0, 0, 0, self.height())
        bg.setColorAt(0.0, QColor(4, 10, 28))
        bg.setColorAt(0.52, QColor(3, 8, 24))
        bg.setColorAt(1.0, QColor(2, 6, 18))
        p.fillRect(self.rect(), bg)

        w = float(self.width())
        h = float(self.height())
        cx, cy = w * 0.5, h * 0.50
        base = min(w, h) * 0.24
        breath = 1.0 + (0.010 + 0.030 * self._motion) * math.sin(self._phase2 * (0.8 + 0.6 * self._motion))

        # Halo central multi-couches (effet "hologramme")
        p.setPen(Qt.PenStyle.NoPen)
        for k, scale in enumerate((2.2, 1.7, 1.2)):
            halo = QRadialGradient(cx, cy, base * scale * breath)
            alpha_boost = int(40 + self._energy * 70)
            halo.setColorAt(0.0, QColor(170, 240, 255, 120 + alpha_boost - k * 25))
            halo.setColorAt(0.34, QColor(70, 160, 255, 70 + alpha_boost - k * 20))
            halo.setColorAt(1.0, QColor(10, 28, 90, 0))
            p.setBrush(halo)
            rr = base * scale * breath
            p.drawEllipse(int(cx - rr), int(cy - rr), int(rr * 2), int(rr * 2))

        # Vignette legere (recentre le regard)
        vignette = QRadialGradient(cx, cy, min(w, h) * 0.68)
        vignette.setColorAt(0.72, QColor(0, 0, 0, 0))
        vignette.setColorAt(1.0, QColor(0, 0, 0, 85))
        p.setBrush(vignette)
        p.setPen(Qt.PenStyle.NoPen)
        p.drawRect(self.rect())

        # Anneaux orbitaux dynamiques
        for i in range(3):
            t = self._phase + i * 1.8
            radius = base * breath * (1.08 + (0.05 + 0.11 * self._motion) * math.sin(t * 0.9))
            ox = math.cos(t) * base * 0.32
            oy = math.sin(t) * base * 0.32
            alpha = int(120 + 85 * self._energy + 25 * math.sin(t * 1.4))
            pen = QPen(QColor(120 + i * 30, 180, 255, max(55, min(255, alpha))), 3.0)
            p.setPen(pen)
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(
                int(cx + ox - radius),
                int(cy + oy - radius),
                int(radius * 2),
                int(radius * 2),
            )

        # Fine grille technique (très subtile)
        grid_alpha = int(16 + 10 * self._energy)
        p.setPen(QPen(QColor(110, 170, 240, grid_alpha), 1))
        step = 34
        for gx in range(0, int(w), step):
            p.drawLine(gx, int(h * 0.10), gx, int(h * 0.92))
        for gy in range(int(h * 0.10), int(h * 0.92), step):
            p.drawLine(int(w * 0.10), gy, int(w * 0.90), gy)

        # Arc externe "écoute" plus visible en speaking
        arc_r = base * (1.72 + (0.012 + 0.038 * self._motion) * math.sin(self._phase * 1.2))
        arc_alpha = int(50 + 120 * self._energy)
        pen_arc = QPen(QColor(255, 206, 20, arc_alpha), 3.2)
        p.setPen(pen_arc)
        p.setBrush(Qt.BrushStyle.NoBrush)
        start = int((40 + 25 * math.sin(self._phase)) * 16)
        span = int((210 + 80 * self._energy) * 16)
        p.drawArc(int(cx - arc_r), int(cy - arc_r), int(arc_r * 2), int(arc_r * 2), start, span)
        # seconde impulsion en contre-phase pendant la parole
        if self._motion > 0.35:
            pen_arc2 = QPen(QColor(95, 210, 255, int(80 + 90 * self._energy)), 2.1)
            p.setPen(pen_arc2)
            start2 = int((220 + 35 * math.sin(self._phase * 1.1 + 1.2)) * 16)
            span2 = int((120 + 60 * self._energy) * 16)
            r2 = arc_r * 1.09
            p.drawArc(int(cx - r2), int(cy - r2), int(r2 * 2), int(r2 * 2), start2, span2)

        # Coeur lumineux
        core_r = base * (0.34 + (0.01 + 0.04 * self._motion) * math.sin(self._phase * 2.0 + 0.3))
        p.setPen(QPen(QColor(225, 248, 255, 230), 1.5))
        p.setBrush(QColor(165, 236, 255, int(160 + 60 * self._energy)))
        p.drawEllipse(int(cx - core_r), int(cy - core_r), int(core_r * 2), int(core_r * 2))
        # "noyau vivant" interne
        iris_r = core_r * (0.56 + (0.02 + 0.06 * self._motion) * math.sin(self._phase * 2.8))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor(235, 250, 255, int(125 + 85 * self._energy)))
        p.drawEllipse(int(cx - iris_r), int(cy - iris_r), int(iris_r * 2), int(iris_r * 2))

        # Reflet interne
        shine = QRadialGradient(cx - core_r * 0.38, cy - core_r * 0.45, core_r * 1.35)
        shine.setColorAt(0.0, QColor(255, 255, 255, int(105 + 55 * self._energy)))
        shine.setColorAt(1.0, QColor(255, 255, 255, 0))
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(shine)
        p.drawEllipse(int(cx - core_r), int(cy - core_r), int(core_r * 2), int(core_r * 2))

        # Mini particules en orbite (donnent vie en idle/speaking)
        for j in range(12):
            t = self._phase * (0.8 + j * 0.02) + j * 0.55
            rr = base * (0.95 + 0.28 * math.sin(j * 0.7 + self._phase * 0.35))
            px = cx + math.cos(t) * rr
            py = cy + math.sin(t) * rr * 0.76
            pr = 1.8 + 1.8 * self._energy
            pa = int(55 + 130 * self._energy + 35 * (0.5 + 0.5 * math.sin(t * 1.7)))
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QColor(120, 205, 255, max(35, min(220, pa))))
            p.drawEllipse(int(px - pr), int(py - pr), int(pr * 2), int(pr * 2))
        # particules "jet" en speaking
        if self._motion > 0.45:
            for j in range(10):
                t = self._phase * 2.1 + j * 0.6
                rr = base * (1.25 + 0.18 * math.sin(j + self._phase))
                px = cx + math.cos(t) * rr
                py = cy + math.sin(t) * rr * 0.66
                pr = 1.2 + 1.0 * self._energy
                p.setBrush(QColor(255, 220, 90, int(55 + 120 * self._energy)))
                p.drawEllipse(int(px - pr), int(py - pr), int(pr * 2), int(pr * 2))

        # Barres de parole (style VU meter) : calmes en idle, actives en speaking.
        n = 13
        bw = 8.0
        gap = 5.0
        total = n * bw + (n - 1) * gap
        x0 = cx - total * 0.5
        yb = h * 0.84
        for i in range(n):
            phase = self._phase * 2.0 + i * 0.55
            voice_punch = (0.5 + 0.5 * math.sin(self._phase * 3.2 + i * 0.14))
            amp = (
                5.0
                + (52.0 * self._energy) * ((0.5 + 0.5 * math.sin(phase)) ** 1.55) * (0.82 + 0.38 * voice_punch)
            )
            x = x0 + i * (bw + gap)
            y = yb - amp
            p.setPen(Qt.PenStyle.NoPen)
            # gradient barre pour rendu glossy
            bar = QLinearGradient(x, y, x, yb)
            bar.setColorAt(0.0, QColor(255, 236, 110, int(130 + 110 * self._energy)))
            bar.setColorAt(1.0, QColor(255, 189, 15, int(110 + 100 * self._energy)))
            p.setBrush(bar)
            p.drawRoundedRect(int(x), int(y), int(bw), int(amp), 3, 3)
            # highlight vertical
            p.setBrush(QColor(255, 255, 255, int(26 + 40 * self._energy)))
            p.drawRoundedRect(int(x + 1), int(y + 1), int(max(1.0, bw * 0.28)), int(max(2.0, amp - 2)), 2, 2)

        # Scanline subtile (effet techno)
        p.setPen(QPen(QColor(190, 220, 255, int(10 + 8 * self._energy)), 1))
        for sy in range(int(h * 0.12), int(h * 0.92), 4):
            p.drawLine(int(w * 0.10), sy, int(w * 0.90), sy)

        # Sous-titre intégré dans le canvas
        p.setPen(QColor(210, 230, 255, 190))
        p.drawText(
            int(cx - 150),
            int(h * 0.94),
            300,
            24,
            int(Qt.AlignmentFlag.AlignCenter),
            "Dexia AI Voice",
        )


class MainWindow(QMainWindow):
    """Notification fin de programme (thread-safe)."""

    program_finished = Signal(str)
    _blockly_step_progress = Signal(int, str)
    trajectory_progress = Signal(int, int, list)
    trajectory_play_finished = Signal()
    # Mouvements articulation/pince depuis un worker thread → barre d’état (thread-safe).
    _intelligent_motion_status = Signal(str, int)

    PAGE_CONTROL = 0
    PAGE_PROGRAM = 1
    PAGE_VOICE = 2
    PAGE_INTEL_PICK = 3
    # Colonne gauche du splitter principal : pilotage/programme vs mode tracking.
    PAGE_WORKSPACE_LEFT_MAIN = 0
    PAGE_WORKSPACE_LEFT_TRACKING = 1

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("DeXia Robotics Interface")
        self.setWindowFlags(self.windowFlags() | Qt.WindowType.FramelessWindowHint)
        self.setMinimumSize(880, 560)
        if _dexia_windowed_mode():
            self.resize(1480, 920)
        else:
            scr = QGuiApplication.primaryScreen()
            if scr is not None:
                self.setGeometry(scr.geometry())
        _ico = Path(__file__).resolve().parent / "image" / "DEXIA.png"
        if _ico.is_file():
            self.setWindowIcon(QIcon(str(_ico)))

        self._controller = DexiaRobotController()
        # Un seul mouvement « intelligent » à la fois (file attend derrière le lock, sans bloquer Qt).
        self._intelligent_motion_lock = threading.Lock()
        # init_ros() lance un executor rclpy en arrière-plan ; si on l'appelle pendant la construction
        # de la fenêtre (WebEngine, effets graphiques), des segfaults intermittents apparaissent.
        self._ros_ok = False
        self._ros_bootstrap_done = False
        _defer_ros_ms = int(os.environ.get("DEXIA_DEFER_ROS_INIT_MS", "500").strip() or "500")
        QTimer.singleShot(max(0, _defer_ros_ms), self._bootstrap_ros_after_ui_ready)
        # Do not publish /robot_description from here: robot_state_publisher (bundled with embedded
        # RViz) already latches the same topic; a second publisher causes flicker / wrong model.
        self._program_thread: Optional[threading.Thread] = None
        self._saved_trajectory: list[list[float]] = []
        self._trajectory_thread: Optional[threading.Thread] = None
        self._current_file: Optional[str] = None
        self._suspend_history = False
        self._history: list[list] = [[]]
        self._history_cursor = 0
        self._last_feedback_version = -1
        self._hist_timer = QTimer(self)
        self._hist_timer.setSingleShot(True)
        self._hist_timer.timeout.connect(self._commit_history_snapshot)

        self._angle_unit = "rad"
        self._ui_language = "en"
        self._dexia_launch_overlay = None
        self._arm_mode = ArmControlMode.MANUAL.value
        self._user_role = "Utilisateur"
        self._user_profile: dict[str, str] = {
            "source": "user",
            "role": "",
            "username": "",
            "email": "",
        }

        self._toolbar = TopToolbar()
        self._main_toolbar = self.addToolBar("Main")
        self._main_toolbar.setObjectName("MainToolBar")
        self._main_toolbar.setMovable(False)
        self._main_toolbar.setFloatable(False)
        self._main_toolbar.setContentsMargins(0, 0, 0, 0)
        self._main_toolbar.addWidget(self._toolbar)
        self._main_toolbar.hide()

        self._phase_stack = QStackedWidget()
        self.setCentralWidget(self._phase_stack)
        self._login_page = LoginPage(self)
        self._login_page.login_succeeded.connect(self._on_login_succeeded)
        self._phase_stack.addWidget(self._login_page)

        central = QWidget()
        central.setObjectName("AppCentral")
        central.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._main_workspace = central
        self._phase_stack.addWidget(central)
        self._phase_stack.setCurrentIndex(0)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        self._arm_mode_bar = ArmModeSelectorBar()
        self._arm_mode_bar.mode_changed.connect(self._on_arm_mode_changed)
        outer.addWidget(self._arm_mode_bar)

        self._main_body = QFrame()
        self._main_body.setObjectName("MainBodyContainer")
        self._main_body.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._main_inner = QWidget(self._main_body)
        self._main_inner.setObjectName("MainBodyInner")
        inner_l = QVBoxLayout(self._main_inner)
        inner_l.setContentsMargins(0, 0, 0, 0)
        inner_l.setSpacing(0)

        shell_header = QFrame()
        shell_header.setObjectName("HeaderShell")
        shell_header_layout = QHBoxLayout(shell_header)
        shell_header_layout.setContentsMargins(10, 6, 10, 6)
        shell_header_layout.setSpacing(14)
        title_col = QVBoxLayout()
        title_col.setContentsMargins(0, 0, 0, 0)
        title_col.setSpacing(2)
        title_lbl = QLabel("DeXia")
        title_lbl.setObjectName("HeaderTitle")
        subtitle_lbl = QLabel("Pilotage manuel · programme blocs")
        subtitle_lbl.setObjectName("HeaderSubtitle")
        title_col.addWidget(title_lbl)
        title_col.addWidget(subtitle_lbl)
        shell_header_layout.addLayout(title_col)
        shell_header_layout.addStretch(1)
        self._status_chip = StatusChip("ROS")
        self._status_chip.setMinimumWidth(110)
        # Masqué globalement à la demande UI (ne plus afficher le bouton ROS READY).
        self._status_chip.hide()
        self._segment_nav = _SegmentNavigation()
        shell_header_layout.addWidget(self._segment_nav, 0)

        workspace_shell = ModernCard()
        workspace_shell.setObjectName("WorkspaceArea")
        workspace_shell.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        workspace_layout = QHBoxLayout(workspace_shell)
        workspace_layout.setContentsMargins(4, 4, 4, 4)
        workspace_layout.setSpacing(6)

        self._nav = LeftNavRail()
        self._stack = QStackedWidget()
        self._stack.setObjectName("MainPagesStack")
        self._stack.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

        self._control_scroll = QScrollArea()
        self._control_scroll.setWidgetResizable(True)
        self._control_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._control_scroll.setMinimumWidth(280)
        self._control_scroll.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._control = ControlPanel()
        self._control_scroll.setWidget(self._control)
        _soft_shadow(self._control, blur=38, y=16, alpha=45)
        self._stack.addWidget(self._control_scroll)

        from dexia_robot_interface.ui.blockly_view import BlocklyProgrammingPanel

        self._blocks = BlocklyProgrammingPanel()
        self._stack.addWidget(self._blocks)
        self._voice_visual_speaking = False
        self._voice_state_version_seen = -1
        self._voice_agent_proc: subprocess.Popen | None = None
        self._voice_last_cmd_tuple: tuple[str, ...] | None = None
        self._voice_process_active = False
        self._voice_launch_in_progress = False
        self._intelligent_ros_proc: subprocess.Popen | None = None
        self._intelligent_ros_warned_no_ws = False
        self._intel_stack_synced_for_mode: str | None = None
        self._voice_watchdog = QTimer(self)
        self._voice_watchdog.setInterval(1200)
        self._voice_watchdog.timeout.connect(self._poll_voice_process)
        self._voice_watchdog.start()
        self._voice_agent_page = self._build_voice_agent_page()
        self._stack.addWidget(self._voice_agent_page)
        self._intelligent_pick_page = self._build_intelligent_pick_place_page()
        self._stack.addWidget(self._intelligent_pick_page)
        self._stack.currentChanged.connect(self._on_main_stack_page_changed)
        self._user_settings_dialog = UserSettingsDialog(self)
        self._user_settings_dialog.set_access_role(self._user_role)
        self._user_settings_dialog.set_current_user(self._user_profile)

        self._tracking_panel = TrackingHandPanel()
        self._tracking_panel.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

        splitter = WorkspaceMonitorSplitter()
        splitter.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        left_pane = ModernCard()
        left_pane.setObjectName("MainPaneCard")
        left_pane.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        left_pane_l = QVBoxLayout(left_pane)
        left_pane_l.setContentsMargins(4, 4, 4, 4)
        left_pane_l.setSpacing(0)
        left_pane_l.addWidget(self._stack)
        self._workspace_left_stack = QStackedWidget()
        self._workspace_left_stack.setObjectName("WorkspaceLeftStack")
        self._workspace_left_stack.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._workspace_left_stack.addWidget(left_pane)
        self._workspace_left_stack.addWidget(self._tracking_panel)
        self._workspace_left_stack.setCurrentIndex(self.PAGE_WORKSPACE_LEFT_MAIN)
        splitter.addWidget(self._workspace_left_stack)
        self._viewer = RobotViewerPanel()
        self._viewer.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        _soft_shadow(self._viewer, blur=42, y=18, alpha=50)
        right_pane = ModernCard()
        right_pane.setObjectName("SidePaneCard")
        right_pane.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        right_pane_l = QVBoxLayout(right_pane)
        right_pane_l.setContentsMargins(4, 4, 4, 4)
        right_pane_l.setSpacing(0)
        right_pane_l.addWidget(self._viewer)
        splitter.addWidget(right_pane)
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 6)
        self._splitter = splitter
        self._left_pane = left_pane
        self._right_pane = right_pane
        self._split_initial_done = False
        self._fullscreen_layout_check_done = False

        self._nav.hide()
        workspace_layout.addWidget(splitter, 1)

        inner_l.addWidget(shell_header)
        inner_l.addWidget(workspace_shell, 1)

        self._main_body_blur = QGraphicsBlurEffect(self._main_inner)
        self._main_body_blur.setBlurRadius(0)

        self._mode_overlay = ModeLockedOverlay(self._main_body, logo_path=_dexia_lock_logo_path())
        self._mode_overlay.sync_caption_for_theme(saved_theme_mode())
        self._mode_overlay.hide()

        self._main_body.installEventFilter(self)
        outer.addWidget(self._main_body, 1)

        self._status = QStatusBar()
        self._status.setObjectName("AppStatusBar")
        self.setStatusBar(self._status)
        self._status.hide()
        self._intelligent_motion_status.connect(self._on_intelligent_motion_status_msg)

        self._wire()
        self._apply_arm_mode_ui()
        self._segment_nav.page_selected.connect(self._set_page_animated)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh_telemetry)
        self._timer.start(50)
        self._pending_live_joints: list[float] | None = None
        self._live_sender_lock = threading.Lock()
        self._live_sender_event = threading.Event()
        self._live_sender_stop = threading.Event()
        self._live_sender_thread = threading.Thread(
            target=self._live_sender_loop,
            name="dexia-live-sender",
            daemon=True,
        )
        self._live_sender_thread.start()

        self._control.set_ports(SerialArduinoBridge.list_ports())
        self._viewer.set_robot_ok(True)
        self._viewer.set_estop_active(False)
        self._viewer.set_trajectory_state("Inactif")
        self._set_status_chip("Démarrage", False)
        self._toolbar.set_connection_status("Non connecté", False)
        self._toolbar.set_theme_mode(saved_theme_mode(), emit=False)
        self._toolbar.sync_window_chrome_state(False)
        self._page_anim: Optional[QPropertyAnimation] = None
        self._intro_motion_done = False
        self._intro_anims: list[QPropertyAnimation] = []
        self._nav.page_changed.connect(self._set_page_animated)

        self._status.showMessage("Initialisation ROS après chargement de l'interface…")

    def _bootstrap_ros_after_ui_ready(self) -> None:
        if self._ros_bootstrap_done:
            return
        self._ros_bootstrap_done = True
        try:
            self._ros_ok = bool(self._controller.init_ros())
        except Exception:
            self._ros_ok = False
        self._viewer.set_trajectory_state("Inactif" if not self._ros_ok else "ROS 2 / bridge")
        self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)
        if self._ros_ok:
            self._status.showMessage("ROS 2 actif (optionnel).", 5000)
        else:
            self._status.showMessage("Mode simulation / série — ROS 2 non détecté.")

    def _set_status_chip(self, text: str, ok: bool) -> None:
        self._status_chip.setText(text)
        self._status_chip.set_ok(ok)

    def _apply_initial_split_once(self) -> None:
        """Premier cadrage seulement — ne pas écraser le redimensionnement manuel du splitter."""
        if self._split_initial_done:
            return
        self._split_initial_done = True
        total = max(400, int(self._splitter.width()))
        left = int(total * 0.40)
        right = max(200, total - left)
        self._splitter.setSizes([left, right])

    def _reassert_fullscreen_if_underfilled(self) -> None:
        """Si le WM n’a pas appliqué le plein écran, réaligne sur la géométrie de l’écran."""
        if _dexia_windowed_mode():
            return
        screen = self.screen() or QGuiApplication.primaryScreen()
        if screen is None:
            return
        g = screen.geometry()
        fg = self.frameGeometry()
        if fg.width() < int(g.width() * 0.9) or fg.height() < int(g.height() * 0.9):
            self.setGeometry(g)
            self.showFullScreen()

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        if not self._fullscreen_layout_check_done and not _dexia_windowed_mode():
            self._fullscreen_layout_check_done = True
            QTimer.singleShot(0, self._reassert_fullscreen_if_underfilled)
            QTimer.singleShot(120, self._reassert_fullscreen_if_underfilled)
        QTimer.singleShot(0, self._apply_initial_split_once)
        QTimer.singleShot(0, self._play_intro_motion_once)
        QTimer.singleShot(0, self._sync_main_body_layers)
        self._toolbar.sync_window_chrome_state(self.isMaximized() or self.isFullScreen())

    def changeEvent(self, event) -> None:  # noqa: N802
        if event.type() == QEvent.Type.WindowStateChange:
            self._toolbar.sync_window_chrome_state(self.isMaximized() or self.isFullScreen())
        super().changeEvent(event)

    def moveEvent(self, event) -> None:  # noqa: N802
        super().moveEvent(event)
        if self._dexia_launch_overlay is not None:
            self._dexia_launch_overlay.resize_to_window()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        if self._dexia_launch_overlay is not None:
            self._dexia_launch_overlay.resize_to_window()
        self._sync_main_body_layers()
        pm = getattr(self, "_intel_last_pm", None)
        if pm is not None and not pm.isNull() and hasattr(self, "_intel_video_label"):
            self._intel_set_frame_pixmap(pm)
        if self._arm_mode != ArmControlMode.MANUAL.value:
            return
        w = max(2, int(self._splitter.width()))
        m = max(160, int(w * 0.20))
        self._stack.setMinimumWidth(m)
        self._viewer.setMinimumWidth(m)

    def eventFilter(self, obj: QObject, event: QEvent) -> bool:  # noqa: N802
        if obj is self._main_body and event.type() == QEvent.Type.Resize:
            self._sync_main_body_layers()
        return super().eventFilter(obj, event)

    def _set_page_animated(self, index: int) -> None:
        if self._arm_mode not in (ArmControlMode.MANUAL.value, ArmControlMode.INTELLIGENT.value):
            self._ensure_voice_agent_state()
            return
        index = self._resolve_stack_index_for_mode(index)
        if index == self._stack.currentIndex():
            self._ensure_voice_agent_state()
            return
        if not (0 <= index < self._stack.count()):
            self._ensure_voice_agent_state()
            return
        self._segment_nav.set_active(
            self.PAGE_CONTROL if index in (self.PAGE_CONTROL, self.PAGE_INTEL_PICK) else self.PAGE_PROGRAM
        )
        target = self._stack.widget(index)
        effect = target.graphicsEffect()
        if not isinstance(effect, QGraphicsOpacityEffect):
            effect = QGraphicsOpacityEffect(target)
            target.setGraphicsEffect(effect)
        effect.setOpacity(0.0)
        self._stack.setCurrentIndex(index)

        anim = QPropertyAnimation(effect, b"opacity", self)
        anim.setDuration(280)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.setEasingCurve(QEasingCurve.Type.OutQuart)
        anim.finished.connect(lambda: target.setGraphicsEffect(None))
        self._page_anim = anim
        anim.start()
        self._ensure_voice_agent_state()

    def _resolve_stack_index_for_mode(self, requested: int) -> int:
        """Mappe les onglets selon le mode courant."""
        if self._arm_mode == ArmControlMode.INTELLIGENT.value:
            if requested == self.PAGE_PROGRAM:
                return self.PAGE_VOICE
            return self.PAGE_INTEL_PICK
        if requested == self.PAGE_VOICE:
            return self.PAGE_PROGRAM
        if requested == self.PAGE_INTEL_PICK:
            return self.PAGE_CONTROL
        return requested

    def _build_voice_agent_page(self) -> QWidget:
        page = QFrame()
        page.setObjectName("VoiceAgentPage")
        lay = QVBoxLayout(page)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        title = QLabel("Voice Agent")
        title.setObjectName("PilotageTitle")
        lay.addWidget(title)

        subtitle = QLabel("Agent AI en interaction vocale (mode intelligent).")
        subtitle.setObjectName("PilotageSub")
        lay.addWidget(subtitle)

        cmd_row = QHBoxLayout()
        cmd_row.setSpacing(10)
        self._voice_command_input = QLineEdit()
        self._voice_command_input.setPlaceholderText(
            "Sans micro : ex. met le joint 1 à 60 degrés · ouvre la pince · pince 5 mm"
        )
        voice_send = QPushButton("Envoyer au bras")
        voice_send.setCursor(Qt.CursorShape.PointingHandCursor)
        voice_send.clicked.connect(self._on_voice_text_command_submit)
        self._voice_command_input.returnPressed.connect(self._on_voice_text_command_submit)
        cmd_row.addWidget(self._voice_command_input, 1)
        cmd_row.addWidget(voice_send, 0)
        lay.addLayout(cmd_row)

        self._voice_status_badge = QLabel("Voice: arrêtée")
        self._voice_status_badge.setObjectName("PilotageSub")
        self._voice_status_badge.setStyleSheet(
            "padding:4px 10px; border-radius:10px; background:rgba(120,30,30,0.35);"
            "color:#ffd7d7; font-weight:700;"
        )
        lay.addWidget(self._voice_status_badge)

        card = QFrame()
        card.setObjectName("VoiceGifCard")
        card_lay = QVBoxLayout(card)
        card_lay.setContentsMargins(8, 8, 8, 8)
        card_lay.setSpacing(0)

        self._voice_canvas = VoiceAgentCanvas()
        self._voice_canvas.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        card_lay.addWidget(self._voice_canvas, 1)
        lay.addWidget(card, 1)
        self._set_voice_speaking_visual(False, animated=False)
        return page

    def _build_intelligent_pick_place_page(self) -> QWidget:
        page = QFrame()
        page.setObjectName("IntelligentPickPlacePage")
        page.setStyleSheet("QFrame#IntelligentPickPlacePage { background: transparent; border: none; }")
        lay = QVBoxLayout(page)
        lay.setContentsMargins(14, 12, 14, 12)
        lay.setSpacing(12)

        self._intelligent_top_card = QFrame()
        self._intelligent_top_card.setObjectName("IntelligentTopCard")
        top_lay = QVBoxLayout(self._intelligent_top_card)
        top_lay.setContentsMargins(14, 12, 14, 12)
        top_lay.setSpacing(6)

        self._intelligent_title = QLabel("Pick and Place Intelligent")
        self._intelligent_title.setObjectName("PilotageTitle")
        top_lay.addWidget(self._intelligent_title)

        self._intelligent_subtitle = QLabel("Vue camera + commande texte pour le mode intelligent.")
        self._intelligent_subtitle.setObjectName("PilotageSub")
        top_lay.addWidget(self._intelligent_subtitle)

        status_row = QHBoxLayout()
        status_row.setSpacing(8)
        self._intelligent_chip_mode = QLabel("Mode: Intelligent")
        self._intelligent_chip_mode.setStyleSheet(
            "background:rgba(255,206,10,0.14); color:#ffda4b; border:1px solid rgba(255,206,10,0.46);"
            "border-radius:10px; padding:4px 10px; font-size:11px; font-weight:760;"
        )
        self._intelligent_chip_camera = QLabel("Camera: Waiting")
        self._intelligent_chip_camera.setStyleSheet(
            "background:rgba(93,221,170,0.12); color:#b9f8df; border:1px solid rgba(93,221,170,0.35);"
            "border-radius:10px; padding:4px 10px; font-size:11px; font-weight:760;"
        )
        status_row.addWidget(self._intelligent_chip_mode)
        status_row.addWidget(self._intelligent_chip_camera)
        status_row.addStretch(1)
        top_lay.addLayout(status_row)
        lay.addWidget(self._intelligent_top_card, 0)

        self._intelligent_camera_frame = QFrame()
        self._intelligent_camera_frame.setObjectName("IntelligentCameraFrame")
        self._intelligent_camera_frame.setMinimumHeight(410)
        cam_lay = QVBoxLayout(self._intelligent_camera_frame)
        cam_lay.setContentsMargins(14, 12, 14, 12)
        cam_lay.setSpacing(8)
        self._intelligent_cam_chip = QLabel("LIVE CAMERA")
        self._intelligent_cam_chip.setAlignment(Qt.AlignmentFlag.AlignLeft)
        cam_lay.addWidget(self._intelligent_cam_chip, 0, Qt.AlignmentFlag.AlignLeft)

        self._intelligent_cam_view = QFrame()
        self._intelligent_cam_view.setObjectName("IntelligentCameraView")
        cam_view_lay = QVBoxLayout(self._intelligent_cam_view)
        cam_view_lay.setContentsMargins(8, 8, 8, 8)
        cam_view_lay.setSpacing(2)

        self._intel_cam_stack = QStackedWidget()
        self._intel_cam_stack.setObjectName("IntelligentCamStack")
        self._intel_wait_page = QWidget()
        wait_lay = QVBoxLayout(self._intel_wait_page)
        wait_lay.setContentsMargins(4, 4, 4, 4)
        wait_lay.setSpacing(6)
        wait_lay.addStretch(1)
        self._intelligent_cam_label = QLabel("Caméra (aperçu en pause)")
        self._intelligent_cam_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._intelligent_cam_hint = QLabel(
            "Onglet « Pick and Place » + mode Intelligent : le flux USB s’affiche ici. "
            "Variables : DEXIA_INTELLIGENT_CAMERA_DEVICE=/dev/video2 ou DEXIA_INTELLIGENT_CAMERA_INDEX=2"
        )
        self._intelligent_cam_hint.setWordWrap(True)
        self._intelligent_cam_hint.setAlignment(Qt.AlignmentFlag.AlignCenter)
        wait_lay.addWidget(self._intelligent_cam_label)
        wait_lay.addWidget(self._intelligent_cam_hint)
        wait_lay.addStretch(1)

        self._intel_video_label = QLabel()
        self._intel_video_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._intel_video_label.setMinimumHeight(360)
        self._intel_video_label.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self._intel_video_label.setStyleSheet("background:#0a1028; border-radius:12px;")
        self._intel_video_label.setText("")

        self._intel_cam_stack.addWidget(self._intel_wait_page)
        self._intel_cam_stack.addWidget(self._intel_video_label)
        self._intel_cam_stack.setCurrentIndex(0)
        cam_view_lay.addWidget(self._intel_cam_stack, 1)

        self._intel_cap = None
        self._intel_last_pm: Optional[QPixmap] = None
        self._intel_timer = QTimer(self)
        self._intel_timer.setInterval(33)
        self._intel_timer.timeout.connect(self._intel_grab_frame)

        cam_lay.addWidget(self._intelligent_cam_view, 1)
        lay.addWidget(self._intelligent_camera_frame, 1)

        self._intelligent_cmd_frame = QFrame()
        self._intelligent_cmd_frame.setObjectName("IntelligentCommandFrame")
        cmd_lay = QVBoxLayout(self._intelligent_cmd_frame)
        cmd_lay.setContentsMargins(12, 10, 12, 10)
        cmd_lay.setSpacing(10)

        self._intelligent_cmd_title = QLabel("Commandes intelligentes")
        cmd_lay.addWidget(self._intelligent_cmd_title)

        row = QHBoxLayout()
        row.setSpacing(10)
        self._intelligent_command_input = QLineEdit()
        self._intelligent_command_input.setPlaceholderText(
            "Ex: met le joint 1 à 60 degrés · prends la boîte bleue"
        )
        self._intelligent_command_send = QPushButton("Envoyer")
        self._intelligent_command_send.setCursor(Qt.CursorShape.PointingHandCursor)
        self._intelligent_command_send.setStyleSheet(
            "QPushButton { background:qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #ffdb3a, stop:1 #f1c200);"
            "color:#111937; border:1px solid rgba(255,223,99,0.82); border-radius:11px;"
            "padding:10px 20px; font-weight:850; min-width:126px; font-size:15px; }"
            "QPushButton:hover { background:qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 #ffe25a, stop:1 #f8cb10); }"
            "QPushButton:pressed { background:#e3b700; }"
        )
        self._intelligent_command_send.clicked.connect(self._on_intelligent_command_submit)
        self._intelligent_command_input.returnPressed.connect(self._on_intelligent_command_submit)
        row.addWidget(self._intelligent_command_input, 1)
        row.addWidget(self._intelligent_command_send)
        cmd_lay.addLayout(row)
        lay.addWidget(self._intelligent_cmd_frame, 0)
        self._apply_intelligent_pick_place_theme(saved_theme_mode())
        return page

    def _apply_intelligent_pick_place_theme(self, mode: str) -> None:
        is_light = str(mode).strip().lower() == THEME_LIGHT
        if is_light:
            top_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 rgba(245,248,255,0.98), stop:1 rgba(236,242,255,0.98)); border: 1px solid rgba(120,154,235,0.35); border-radius: 14px;"
            top_title = "background:transparent; color:#1a2b56; font-size:26px; font-weight:850; letter-spacing:0.4px;"
            top_sub = "background:transparent; color:rgba(40,65,115,0.80); font-size:14px;"
            cam_frame_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #eef4ff, stop:1 #e8f0ff); border: 1px solid rgba(131,161,232,0.45); border-radius: 18px;"
            cam_chip_style = "color:#3558a9; font-size:11px; font-weight:800; letter-spacing:1.1px; background:rgba(123,154,235,0.12); border:1px solid rgba(123,154,235,0.45); border-radius:9px; padding:4px 10px;"
            cam_view_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #f8fbff, stop:1 #f0f5ff); border: 1px solid rgba(119,154,235,0.45); border-radius: 14px;"
            cam_txt = "background:transparent; color: rgba(37,61,112,0.90); font-weight: 700; font-size:20px; letter-spacing:0.2px;"
            cam_hint = "background:transparent; color: rgba(64,92,150,0.78); font-size:13px;"
            cmd_frame_bg = "background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 rgba(236,242,255,0.98), stop:1 rgba(229,237,255,0.98)); border: 1px solid rgba(131,161,232,0.45); border-radius: 16px;"
            cmd_title_style = "background:transparent; color:#1e3263; font-size:16px; font-weight:800;"
            cmd_in_style = "QLineEdit { background:#f2f6ff; color:#1f366d; border:1px solid rgba(131,161,232,0.55); border-radius:11px; padding:11px 13px; font-size:14px; } QLineEdit:focus { border:1px solid rgba(255,206,10,0.85); background:#ffffff; }"
        else:
            top_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 rgba(16,28,66,0.95), stop:1 rgba(12,22,54,0.95)); border: 1px solid rgba(120,154,235,0.34); border-radius: 14px;"
            top_title = "background:transparent; color:#f2f6ff; font-size:26px; font-weight:850; letter-spacing:0.4px;"
            top_sub = "background:transparent; color:rgba(214,228,255,0.78); font-size:14px;"
            cam_frame_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #0a1432, stop:1 #112459); border: 1px solid rgba(131,161,232,0.35); border-radius: 18px;"
            cam_chip_style = "color:#cfe0ff; font-size:11px; font-weight:800; letter-spacing:1.1px; background:rgba(123,154,235,0.14); border:1px solid rgba(123,154,235,0.40); border-radius:9px; padding:4px 10px;"
            cam_view_bg = "background: qlineargradient(x1:0,y1:0,x2:1,y2:1, stop:0 #08102a, stop:1 #0a1331); border: 1px solid rgba(119,154,235,0.38); border-radius: 14px;"
            cam_txt = "background:transparent; color: rgba(222,233,255,0.85); font-weight: 700; font-size:20px; letter-spacing:0.2px;"
            cam_hint = "background:transparent; color: rgba(180,200,240,0.75); font-size:13px;"
            cmd_frame_bg = "background: qlineargradient(x1:0,y1:0,x2:0,y2:1, stop:0 rgba(20,33,76,0.74), stop:1 rgba(13,22,52,0.86)); border: 1px solid rgba(131,161,232,0.38); border-radius: 16px;"
            cmd_title_style = "background:transparent; color:#edf4ff; font-size:16px; font-weight:800;"
            cmd_in_style = "QLineEdit { background:#101b42; color:#eef4ff; border:1px solid rgba(131,161,232,0.52); border-radius:11px; padding:11px 13px; font-size:14px; } QLineEdit:focus { border:1px solid rgba(255,206,10,0.85); background:#12204a; }"

        if not hasattr(self, "_intelligent_top_card"):
            return
        self._intelligent_top_card.setStyleSheet(f"QFrame#IntelligentTopCard {{{top_bg}}}")
        self._intelligent_title.setStyleSheet(top_title)
        self._intelligent_subtitle.setStyleSheet(top_sub)
        self._intelligent_camera_frame.setStyleSheet(f"QFrame#IntelligentCameraFrame {{{cam_frame_bg}}}")
        self._intelligent_cam_chip.setStyleSheet(cam_chip_style)
        self._intelligent_cam_view.setStyleSheet(f"QFrame#IntelligentCameraView {{{cam_view_bg}}}")
        self._intelligent_cam_label.setStyleSheet(cam_txt)
        self._intelligent_cam_hint.setStyleSheet(cam_hint)
        self._intelligent_cmd_frame.setStyleSheet(f"QFrame#IntelligentCommandFrame {{{cmd_frame_bg}}}")
        self._intelligent_cmd_title.setStyleSheet(cmd_title_style)
        self._intelligent_command_input.setStyleSheet(cmd_in_style)
        if hasattr(self, "_intel_video_label"):
            self._intel_video_label.setStyleSheet(
                "background:#f4f7ff; border-radius:12px; color:#4a5f90;"
                if is_light
                else "background:#0a1028; border-radius:12px; color:#9aa6c0;"
            )

    def _on_main_stack_page_changed(self, _index: int) -> None:
        self._sync_intelligent_camera_stream()

    def _sync_intelligent_camera_stream(self) -> None:
        if not hasattr(self, "_intel_timer"):
            return
        want = (
            getattr(self, "_arm_mode", "") == ArmControlMode.INTELLIGENT.value
            and self._stack.currentIndex() == self.PAGE_INTEL_PICK
        )
        if want:
            self._intel_camera_start()
        else:
            self._intel_camera_stop()

    def _intel_camera_start(self) -> None:
        if not hasattr(self, "_intel_timer"):
            return
        if self._intel_timer.isActive() and getattr(self, "_intel_cap", None) is not None:
            return
        try:
            import cv2  # type: ignore
        except ImportError:
            self._intelligent_cam_hint.setText("Installez opencv-python pour l’aperçu caméra (pip install opencv-python).")
            self._intel_cam_stack.setCurrentIndex(0)
            self._intelligent_chip_camera.setText("Camera: OpenCV manquant")
            return

        dev, idx, prefer = capture_env_settings()
        self._intel_camera_stop(release_only=True)
        self._intel_cap = open_usb_capture(dev, idx, prefer_v4l2=prefer)
        if self._intel_cap is None:
            self._intelligent_cam_hint.setText(
                "Caméra introuvable. Vérifiez le câble USB, le groupe « video », et définissez par exemple :\n"
                "  export DEXIA_INTELLIGENT_CAMERA_DEVICE=/dev/video2\n"
                "ou  export DEXIA_INTELLIGENT_CAMERA_INDEX=2"
            )
            self._intel_cam_stack.setCurrentIndex(0)
            self._intelligent_chip_camera.setText("Camera: erreur")
            return
        self._intel_cam_stack.setCurrentIndex(1)
        self._intelligent_chip_camera.setText("Camera: Live")
        self._intel_timer.start()

    def _intel_camera_stop(self, *, release_only: bool = False) -> None:
        if hasattr(self, "_intel_timer"):
            self._intel_timer.stop()
        cap = getattr(self, "_intel_cap", None)
        self._intel_cap = None
        self._intel_last_pm = None
        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
        if release_only:
            return
        if hasattr(self, "_intel_cam_stack"):
            self._intel_cam_stack.setCurrentIndex(0)
        if hasattr(self, "_intelligent_chip_camera"):
            self._intelligent_chip_camera.setText("Camera: pause")

    def _intel_set_frame_pixmap(self, pm: QPixmap) -> None:
        if pm.isNull() or not hasattr(self, "_intel_video_label"):
            return
        target = self._intel_video_label.size()
        if target.width() <= 2 or target.height() <= 2:
            self._intel_video_label.setPixmap(pm)
            return
        scaled = pm.scaled(
            target,
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        self._intel_video_label.setPixmap(scaled)

    def _intel_grab_frame(self) -> None:
        cap = getattr(self, "_intel_cap", None)
        if cap is None:
            return
        try:
            import cv2  # type: ignore
        except ImportError:
            self._intel_camera_stop()
            return
        ok, frame = cap.read()
        if not ok or frame is None or frame.size == 0:
            return
        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        h, w, ch = frame.shape
        qimg = QImage(frame.data, w, h, ch * w, QImage.Format.Format_RGB888)
        pm = QPixmap.fromImage(qimg)
        self._intel_last_pm = pm
        self._intel_set_frame_pixmap(pm)

    def _on_intelligent_command_submit(self) -> None:
        if not hasattr(self, "_intelligent_command_input"):
            return
        cmd = self._intelligent_command_input.text().strip()
        self._intelligent_command_input.clear()
        self._dispatch_intelligent_robot_command(cmd)

    def _on_voice_text_command_submit(self) -> None:
        if not hasattr(self, "_voice_command_input"):
            return
        cmd = self._voice_command_input.text().strip()
        self._voice_command_input.clear()
        self._dispatch_intelligent_robot_command(cmd)

    def _on_intelligent_motion_status_msg(self, msg: str, duration_ms: int) -> None:
        """Slot thread-safe : affiche le résultat d’un mouvement lancé en arrière-plan."""
        if hasattr(self, "_status"):
            self._status.showMessage(msg, int(duration_ms))

    def _dispatch_intelligent_robot_command(self, cmd: str) -> None:
        """Interprète une commande texte : exécution des mouvements en thread (ne bloque pas la voix / Qt)."""

        if not cmd:
            return
        goal = parse_voice_robot_text_command(cmd)
        if goal is None:
            self._status.showMessage(
                f"Commande non reconnue (ex. « met le joint 1 à 60 degrés », « ouvre la pince ») : {cmd[:72]}",
                5500,
            )
            return
        if self._controller.is_estop():
            self._status.showMessage("E-stop actif — mouvement annulé.", 4500)
            return

        if goal.get("kind") == "speed_preset":
            pr = str(goal.get("preset", "normal"))
            if self._controller.set_voice_motion_preset(pr):
                labels = {"slow": "lente", "fast": "rapide", "normal": "normale"}
                self._status.showMessage(
                    f"Vitesse des mouvements : {labels.get(pr, pr)}.", 4500
                )
            else:
                self._status.showMessage("Réglage vitesse non reconnu.", 4500)
            return

        if goal.get("kind") == "speed_nudge":
            try:
                dlt = int(goal.get("delta", 0))
            except (TypeError, ValueError):
                dlt = 0
            if dlt in (-1, 1):
                pr = self._controller.nudge_voice_motion_preset(dlt)
                labels = {
                    "slow": "très lente",
                    "normal": "normale",
                    "fast": "rapide",
                }
                hint = " (na9es — un cran plus lent)" if dlt < 0 else " (zid — un cran plus vite)"
                self._status.showMessage(
                    f"Vitesse : {labels.get(pr, pr)}{hint}.",
                    4500,
                )
            else:
                self._status.showMessage("Réglage vitesse (delta) invalide.", 3500)
            return

        mp = goal.get("motion_preset")

        def worker() -> None:
            with self._intelligent_motion_lock:
                try:
                    kind = goal.get("kind")
                    if kind == "home":
                        ok = self._controller.apply_voice_home(motion_preset=mp)
                        self._intelligent_motion_status.emit(
                            "Retour position initiale — envoyé." if ok else "Échec retour position initiale.",
                            5000,
                        )
                        return
                    if kind == "joint_deg":
                        ok = self._controller.apply_voice_joint_deg_goal(
                            int(goal["joint"]),
                            float(goal["deg"]),
                            motion_preset=mp,
                        )
                        if ok:
                            self._intelligent_motion_status.emit(
                                f"Articulation {goal['joint']} → {float(goal['deg']):.1f}° — envoyé.",
                                5000,
                            )
                        else:
                            self._intelligent_motion_status.emit(
                                "Échec envoi articulation (ROS / limites).",
                                6000,
                            )
                        return
                    if kind == "gripper_m":
                        ok = self._controller.apply_voice_gripper_position_m(
                            float(goal["position_m"]),
                            motion_preset=mp,
                        )
                        if ok:
                            self._intelligent_motion_status.emit(
                                f"Pince → {float(goal['position_m'])*1000:.2f} mm — envoyé.",
                                5000,
                            )
                        else:
                            self._intelligent_motion_status.emit("Échec commande pince.", 6000)
                        return
                    if kind == "gripper_open":
                        om = float(os.environ.get("DEXIA_VOICE_GRIPPER_OPEN_M", "0.0"))
                        ok = self._controller.apply_voice_gripper_position_m(
                            om,
                            motion_preset=mp,
                        )
                        self._intelligent_motion_status.emit(
                            "Ouverture pince — envoyé." if ok else "Échec ouverture pince.",
                            5000,
                        )
                        return
                    if kind == "gripper_close":
                        cm = float(os.environ.get("DEXIA_VOICE_GRIPPER_CLOSE_M", "0.0"))
                        ok = self._controller.apply_voice_gripper_position_m(
                            cm,
                            motion_preset=mp,
                        )
                        self._intelligent_motion_status.emit(
                            "Fermeture pince — envoyé." if ok else "Échec fermeture pince.",
                            5000,
                        )
                        return
                except Exception as exc:
                    self._intelligent_motion_status.emit(f"Erreur mouvement : {exc}", 6000)

        threading.Thread(
            target=worker,
            daemon=True,
            name="dexia-intelligent-motion",
        ).start()

    def _intelligent_auto_ros_stack_enabled(self) -> bool:
        return os.environ.get("DEXIA_INTELLIGENT_AUTO_ROS_STACK", "1").strip().lower() not in (
            "0",
            "false",
            "no",
            "off",
        )

    def _intelligent_stack_launch_args(self) -> list[str]:
        args: list[str] = []
        dev = os.environ.get("DEXIA_INTELLIGENT_CAMERA_DEVICE", "").strip()
        if dev:
            args.append(f"camera_device:={dev}")
        idx_raw = os.environ.get("DEXIA_INTELLIGENT_CAMERA_INDEX", "").strip()
        if idx_raw.lstrip("-").isdigit():
            args.append(f"camera_index:={idx_raw}")
        run_det = os.environ.get("DEXIA_INTELLIGENT_RUN_DETECTOR", "1").strip().lower() not in (
            "0",
            "false",
            "no",
            "off",
        )
        args.append(f"run_detector:={'true' if run_det else 'false'}")
        return args

    def _intelligent_subprocess_stdio(self) -> tuple:
        """Par défaut : hériter du terminal (logs visibles). ``DEXIA_INTELLIGENT_SILENT_LOGS=1`` → silence."""
        if os.environ.get("DEXIA_INTELLIGENT_SILENT_LOGS", "").strip().lower() in (
            "1",
            "true",
            "yes",
            "on",
        ):
            return (subprocess.DEVNULL, subprocess.DEVNULL)
        return (None, None)

    def _intelligent_stack_bash_command(self) -> str | None:
        if not self._intelligent_auto_ros_stack_enabled():
            return None
        ws = resolve_ros_workspace_root()
        if ws is None:
            return None
        setup = ws / "install" / "setup.bash"
        if not setup.is_file():
            setup = ws / "install" / "local_setup.bash"
        if not setup.is_file():
            return None
        ros_distro = (os.environ.get("ROS_DISTRO") or "humble").strip() or "humble"
        launch_args = self._intelligent_stack_launch_args()
        arg_str = " ".join(launch_args)
        return (
            f"set -e; source /opt/ros/{ros_distro}/setup.bash && "
            f"source {setup.as_posix()} && "
            f"exec ros2 launch dexia_pick_and_place intelligent_perception_stack.launch.py {arg_str}"
        )

    def _start_intelligent_ros_stack(self) -> None:
        if not self._intelligent_auto_ros_stack_enabled():
            return
        inner = self._intelligent_stack_bash_command()
        if inner is None:
            if not self._intelligent_ros_warned_no_ws:
                self._intelligent_ros_warned_no_ws = True
                self._status.showMessage(
                    "Mode intelligent : pile perception non lancée "
                    "(workspace ROS introuvable ou DEXIA_INTELLIGENT_AUTO_ROS_STACK=0). "
                    "Lancez gemini + pick_place à la main si besoin.",
                    9000,
                )
            return
        proc = self._intelligent_ros_proc
        if proc is not None and proc.poll() is None:
            return
        self._intelligent_ros_warned_no_ws = False
        try:
            preexec_fn = os.setsid if os.name != "nt" else None
            out_err = self._intelligent_subprocess_stdio()
            self._intelligent_ros_proc = subprocess.Popen(
                ["bash", "-lc", inner],
                cwd=str(Path.home()),
                stdout=out_err[0],
                stderr=out_err[1],
                preexec_fn=preexec_fn,
            )
            self._status.showMessage(
                "Mode intelligent : perception Gemini + pick_place démarrées "
                "(prérequis : dexia_real_pickplace déjà lancé).",
                5500,
            )
        except Exception as exc:
            self._intelligent_ros_proc = None
            self._status.showMessage(f"Échec démarrage pile perception : {exc}", 8000)

    def _stop_intelligent_ros_stack(self) -> None:
        proc = self._intelligent_ros_proc
        self._intelligent_ros_proc = None
        if proc is None:
            return
        if proc.poll() is not None:
            return
        try:
            if os.name != "nt":
                os.killpg(proc.pid, signal.SIGTERM)
            else:
                proc.terminate()
            proc.wait(timeout=3.0)
        except Exception:
            try:
                if os.name != "nt":
                    os.killpg(proc.pid, signal.SIGKILL)
                else:
                    proc.kill()
            except Exception:
                pass

    def _sync_intelligent_ros_stack(self) -> None:
        if self._arm_mode == ArmControlMode.INTELLIGENT.value:
            self._start_intelligent_ros_stack()
        else:
            self._stop_intelligent_ros_stack()

    def _sync_intelligent_ros_stack_if_needed(self) -> None:
        if self._intel_stack_synced_for_mode == self._arm_mode:
            return
        self._intel_stack_synced_for_mode = self._arm_mode
        self._sync_intelligent_ros_stack()

    def _set_voice_speaking_visual(self, speaking: bool, *, animated: bool = True) -> None:
        if speaking == self._voice_visual_speaking:
            return
        if hasattr(self, "_voice_canvas"):
            self._voice_canvas.set_voice_state("speaking" if speaking else "listening")
        self._voice_visual_speaking = speaking
        if not animated:
            return

    def _voice_should_run(self) -> bool:
        return self._arm_mode == ArmControlMode.INTELLIGENT.value

    def _voice_launch_command(self) -> list[str]:
        cmd = ["python3", str(self._voice_agent_script_path())]
        if os.environ.get("DEXIA_VOICE_WITH_ROBOT", "0").strip().lower() in ("1", "true", "yes", "on"):
            cmd.append("--with-robot")
        elif self._arm_mode == ArmControlMode.INTELLIGENT.value:
            cmd.extend(["--connect-pick-place", "--with-ui-link"])
        else:
            cmd.append("--with-ui-link")
        return cmd

    def _voice_agent_script_path(self) -> Path:
        ws = os.environ.get("DEXIA_WORKSPACE", "").strip()
        if ws:
            return Path(ws).expanduser() / "src" / "mtc_tutorial" / "scripts" / "voice_agent_node.py"
        here = Path(__file__).resolve()
        # .../applications/interface-graphique/interface_dexia/dexia_robot_interface/ui/main_window.py
        # -> root workspace usually 5 niveaux plus haut
        return here.parents[5] / "src" / "mtc_tutorial" / "scripts" / "voice_agent_node.py"

    def _set_voice_badge(self, active: bool, detail: str = "") -> None:
        if not hasattr(self, "_voice_status_badge"):
            return
        if active:
            text = "Voice: active"
            if detail:
                text += f" ({detail})"
            self._voice_status_badge.setText(text)
            self._voice_status_badge.setStyleSheet(
                "padding:4px 10px; border-radius:10px; background:rgba(26,120,58,0.35);"
                "color:#d6ffe4; font-weight:700;"
            )
        else:
            text = "Voice: arrêtée"
            if detail:
                text += f" ({detail})"
            self._voice_status_badge.setText(text)
            self._voice_status_badge.setStyleSheet(
                "padding:4px 10px; border-radius:10px; background:rgba(120,30,30,0.35);"
                "color:#ffd7d7; font-weight:700;"
            )

    def _start_voice_agent(self) -> None:
        desired = tuple(self._voice_launch_command())
        proc = self._voice_agent_proc
        if proc is not None and proc.poll() is None:
            if self._voice_last_cmd_tuple == desired:
                self._voice_process_active = True
                self._set_voice_badge(True)
                return
            self._stop_voice_agent()
        script = self._voice_agent_script_path()
        if not script.is_file():
            self._voice_process_active = False
            self._set_voice_badge(False, "script introuvable")
            self._status.showMessage(f"Voice non lancée: script introuvable ({script})", 6000)
            return
        if self._voice_launch_in_progress:
            return
        self._voice_launch_in_progress = True
        try:
            creationflags = 0
            preexec_fn = None
            if os.name != "nt":
                preexec_fn = os.setsid
            else:
                creationflags = subprocess.CREATE_NEW_PROCESS_GROUP  # type: ignore[attr-defined]
            out_err = self._intelligent_subprocess_stdio()
            self._voice_agent_proc = subprocess.Popen(
                list(desired),
                cwd=str(script.parents[4]),  # workspace root
                env=os.environ.copy(),
                stdout=out_err[0],
                stderr=out_err[1],
                preexec_fn=preexec_fn,
                creationflags=creationflags,
            )
            self._voice_last_cmd_tuple = desired
            self._voice_process_active = True
            self._set_voice_badge(True)
            self._status.showMessage("Voice agent lancé automatiquement.", 3500)
        except Exception as exc:
            self._voice_agent_proc = None
            self._voice_last_cmd_tuple = None
            self._voice_process_active = False
            self._set_voice_badge(False, "erreur démarrage")
            self._status.showMessage(f"Échec démarrage voice: {exc}", 7000)
        finally:
            self._voice_launch_in_progress = False

    def _stop_voice_agent(self) -> None:
        proc = self._voice_agent_proc
        self._voice_agent_proc = None
        self._voice_last_cmd_tuple = None
        self._voice_process_active = False
        self._set_voice_speaking_visual(False, animated=True)
        self._set_voice_badge(False)
        if proc is None:
            return
        if proc.poll() is not None:
            return
        try:
            if os.name != "nt":
                os.killpg(proc.pid, signal.SIGTERM)
            else:
                proc.terminate()
            proc.wait(timeout=2.5)
        except Exception:
            try:
                if os.name != "nt":
                    os.killpg(proc.pid, signal.SIGKILL)
                else:
                    proc.kill()
            except Exception:
                pass

    def _poll_voice_process(self) -> None:
        proc = self._voice_agent_proc
        if proc is not None and proc.poll() is not None:
            self._voice_agent_proc = None
            self._voice_last_cmd_tuple = None
            self._voice_process_active = False
            self._set_voice_badge(False, "processus terminé")
        self._ensure_voice_agent_state()

    def _ensure_voice_agent_state(self) -> None:
        if self._voice_should_run():
            self._start_voice_agent()
        else:
            self._stop_voice_agent()

    def _play_intro_motion_once(self) -> None:
        if self._intro_motion_done:
            return
        self._intro_motion_done = True
        self._intro_anims.clear()
        for idx, widget in enumerate((self._left_pane, self._right_pane)):
            effect = QGraphicsOpacityEffect(widget)
            effect.setOpacity(0.0)
            widget.setGraphicsEffect(effect)
            anim = QPropertyAnimation(effect, b"opacity", self)
            anim.setDuration(380 + idx * 110)
            anim.setStartValue(0.0)
            anim.setEndValue(1.0)
            anim.setEasingCurve(QEasingCurve.Type.OutQuart)
            anim.finished.connect(lambda w=widget: w.setGraphicsEffect(None))
            self._intro_anims.append(anim)
            anim.start()

    def _wire(self) -> None:
        self._toolbar.new_clicked.connect(self._on_new)
        self._toolbar.save_clicked.connect(self._on_save)
        self._toolbar.load_clicked.connect(self._on_load)
        self._toolbar.user_settings_clicked.connect(self._open_user_settings)
        self._toolbar.disconnect_requested.connect(self._on_serial_disconnect)
        self._toolbar.refresh_ports_requested.connect(self._on_refresh_ports)
        self._toolbar.window_minimize_clicked.connect(self._on_window_minimize)
        self._toolbar.window_toggle_max_clicked.connect(self._on_window_toggle_maximize)
        self._toolbar.window_close_clicked.connect(self._on_window_close)
        self._toolbar.theme_changed.connect(self._on_theme_changed)
        self.program_finished.connect(self._on_program_finished_msg)
        self._blockly_step_progress.connect(self._on_blockly_step_progress)

        self._sc_undo = QShortcut(QKeySequence.StandardKey.Undo, self, self._on_undo)
        self._sc_redo = QShortcut(QKeySequence.StandardKey.Redo, self, self._on_redo)

        self._blocks.program_changed.connect(self._on_program_changed)
        self._blocks.run_program_requested.connect(self._on_run)
        self._control.joints_changed.connect(self._on_free_motion)
        self._control.connect_serial_clicked.connect(self._on_serial_connect)
        self._control.disconnect_serial_clicked.connect(self._on_serial_disconnect)
        self._control.refresh_serial_ports_clicked.connect(self._on_refresh_ports)
        self._control.free_motion_toggled.connect(self._viewer.set_learning_ui)
        self._control.save_position_clicked.connect(self._on_save_position)
        self._control.run_program_clicked.connect(self._on_run)
        self._control.trajectory_save_clicked.connect(self._on_trajectory_save)
        self._control.trajectory_play_clicked.connect(self._on_trajectory_play)
        self._control.trajectory_clear_clicked.connect(self._on_trajectory_clear)
        self.trajectory_progress.connect(
            self._slot_trajectory_progress, Qt.ConnectionType.QueuedConnection
        )
        self.trajectory_play_finished.connect(self._on_trajectory_play_finished)

        self._control.home_clicked.connect(self._on_home)
        self._control.move_axes_clicked.connect(self._on_move_axes)
        self._control.cancel_clicked.connect(self._on_stop)

        self._viewer.reset_estop_clicked.connect(self._on_reset_estop)
        self._viewer.learning_mode_toggled.connect(self._control.set_free_motion_ui)
        self._user_settings_dialog.credentials_saved.connect(
            lambda email: self._status.showMessage(f"Compte mis à jour : {email}", 3500)
        )

    def _on_login_succeeded(self, role: str, profile: dict[str, str]) -> None:
        self._user_role = "Admin" if str(role).strip().lower() == "admin" else "Utilisateur"
        self._user_profile = dict(profile)
        self._user_settings_dialog.set_access_role(self._user_role)
        self._user_settings_dialog.set_current_user(self._user_profile)
        self._main_toolbar.show()
        self._status.show()
        ws = self._main_workspace
        fade = QGraphicsOpacityEffect(ws)
        fade.setOpacity(0.0)
        ws.setGraphicsEffect(fade)
        self._phase_stack.setCurrentIndex(1)
        anim = QPropertyAnimation(fade, b"opacity", self)
        anim.setDuration(340)
        anim.setStartValue(0.0)
        anim.setEndValue(1.0)
        anim.setEasingCurve(QEasingCurve.Type.OutCubic)
        anim.finished.connect(lambda: ws.setGraphicsEffect(None))
        self._workspace_fade_anim = anim
        anim.start()
        self._toolbar.sync_window_chrome_state(self.isMaximized() or self.isFullScreen())
        self._intro_motion_done = False
        QTimer.singleShot(0, self._apply_initial_split_once)
        QTimer.singleShot(0, self._play_intro_motion_once)
        QTimer.singleShot(90, self._schedule_workspace_splash)

    def _schedule_workspace_splash(self) -> None:
        import traceback

        try:
            from dexia_robot_interface.ui.launch_splash import launch_splash_disabled, schedule_launch_splash

            if launch_splash_disabled():
                return
            self._toolbar.brand_logo_label().hide()
            schedule_launch_splash(self, self._toolbar.brand_logo_label(), delay_ms=0)
        except Exception:
            traceback.print_exc()

    def _open_user_settings(self) -> None:
        self._user_settings_dialog.open_with_latest_values()

    def _on_arm_mode_changed(self, _mode: str) -> None:
        self._apply_arm_mode_ui()
        if self._arm_mode == ArmControlMode.INTELLIGENT.value:
            self._segment_nav.set_labels(
                {
                    self.PAGE_CONTROL: "PICK AND PLACE",
                    self.PAGE_PROGRAM: "VOICE",
                }
            )
        else:
            self._set_voice_speaking_visual(False, animated=True)
            self._segment_nav.set_labels(
                {
                    self.PAGE_CONTROL: "PILOTAGE",
                    self.PAGE_PROGRAM: "PROGRAMME",
                }
            )
        # Conserve l'onglet logique en changeant de mode (Programme <-> Voice).
        current = self._stack.currentIndex()
        if current in (self.PAGE_PROGRAM, self.PAGE_VOICE):
            self._set_page_animated(self.PAGE_PROGRAM)
        else:
            self._set_page_animated(self.PAGE_CONTROL)
        labels = {
            ArmControlMode.MANUAL.value: "Manuel",
            ArmControlMode.INTELLIGENT.value: "Intelligent",
            ArmControlMode.TRACKING.value: "Tracking",
        }
        self._status.showMessage(f"Mode bras : {labels.get(self._arm_mode, self._arm_mode)}", 5000)
        self._ensure_voice_agent_state()
        self._sync_intelligent_camera_stream()

    def _apply_arm_mode_ui(self) -> None:
        # Toujours dériver du QButtonGroup ; si « Manuel » est déjà coché, priorité absolue (pas d’overlay bloquant).
        if self._arm_mode_bar.manual_is_checked():
            self._arm_mode = ArmControlMode.MANUAL.value
        else:
            self._arm_mode = self._arm_mode_bar.resolved_mode_key()
        manual = self._arm_mode == ArmControlMode.MANUAL.value
        intelligent = self._arm_mode == ArmControlMode.INTELLIGENT.value
        tracking = self._arm_mode == ArmControlMode.TRACKING.value
        interactive = manual or intelligent
        self._toolbar.set_operational_controls_enabled(interactive)
        self._segment_nav.setEnabled(interactive)
        self._status_chip.setEnabled(interactive)
        self._stack.setEnabled(interactive)
        self._sc_undo.setEnabled(interactive)
        self._sc_redo.setEnabled(interactive)
        self._splitter.setVisible(True)
        if tracking:
            self._segment_nav.hide()
            self._workspace_left_stack.setCurrentIndex(self.PAGE_WORKSPACE_LEFT_TRACKING)
            self._tracking_panel.start()
            QTimer.singleShot(0, self._restore_split_for_tracking)
        else:
            self._segment_nav.show()
            self._workspace_left_stack.setCurrentIndex(self.PAGE_WORKSPACE_LEFT_MAIN)
            self._tracking_panel.stop()
        if manual:
            self._main_body_blur.setBlurRadius(0)
            self._main_inner.setGraphicsEffect(None)
            self._main_inner.setEnabled(True)
            self._main_inner.raise_()
            QTimer.singleShot(0, self._restore_split_for_manual)
        elif tracking:
            self._main_body_blur.setBlurRadius(0)
            self._main_inner.setGraphicsEffect(None)
            self._main_inner.setEnabled(True)
            self._main_inner.raise_()
        else:
            # Mode intelligent : activation immediate, sans overlay/popup ni flou.
            self._main_body_blur.setBlurRadius(0)
            self._main_inner.setGraphicsEffect(None)
            self._main_inner.setEnabled(True)
            self._main_inner.raise_()
            QTimer.singleShot(0, self._restore_split_for_manual)
        self._mode_overlay.hide()
        self._mode_overlay.lower()
        self._sync_main_body_layers()

    def _restore_split_for_manual(self) -> None:
        self._right_pane.setVisible(True)
        total = max(400, int(self._splitter.width()))
        self._splitter.setSizes([int(total * 0.40), max(200, int(total * 0.60))])

    def _restore_split_for_tracking(self) -> None:
        """Caméra (gauche) et suivi 3D / télémétrie (droite) avec largeurs équilibrées."""
        self._right_pane.setVisible(True)
        total = max(400, int(self._splitter.width()))
        self._splitter.setSizes([int(total * 0.46), max(200, int(total * 0.54))])

    def _sync_main_body_layers(self) -> None:
        if not hasattr(self, "_main_body") or not hasattr(self, "_main_inner"):
            return
        if self._arm_mode_bar.manual_is_checked():
            resolved = ArmControlMode.MANUAL.value
        else:
            resolved = self._arm_mode_bar.resolved_mode_key()
        self._arm_mode = resolved
        r = self._main_body.contentsRect()
        self._main_inner.setGeometry(r)
        self._mode_overlay.setGeometry(r)
        self._mode_overlay.hide()
        self._mode_overlay.lower()
        self._main_inner.raise_()
        self._sync_intelligent_ros_stack_if_needed()

    def _on_window_minimize(self) -> None:
        self.showMinimized()

    def _on_window_toggle_maximize(self) -> None:
        if self.isFullScreen():
            # showNormal() seul laissait la fenêtre à ~1480×920 ; maximiser remplit l’écran utile.
            self.showMaximized()
        else:
            self.showFullScreen()

    def _on_window_close(self) -> None:
        self.close()

    def _on_home(self) -> None:
        zeros = [0.0] * 7
        self._control.set_joint_values(zeros)
        self._controller.plan_and_execute_joints(
            zeros, duration_s=2.0, skip_moveit=True, blocking_hw=True
        )

    def _on_move_axes(self) -> None:
        j = self._control.get_joint_values()
        self._controller.plan_and_execute_joints(
            j, duration_s=2.5, skip_moveit=True, blocking_hw=True
        )

    def _refresh_telemetry(self) -> None:
        # Garde-fou UI: si le mode visible change (ou se désynchronise), on réapplique l'état complet.
        resolved_mode = self._arm_mode_bar.resolved_mode_key()
        if resolved_mode != self._arm_mode:
            self._apply_arm_mode_ui()
        elif self._mode_overlay.isVisible():
            self._mode_overlay.hide()
            self._mode_overlay.lower()
        voice_version = self._controller.get_voice_state_version()
        if voice_version != self._voice_state_version_seen:
            self._voice_state_version_seen = voice_version
            voice_state = self._controller.get_voice_state()
            speaking = (
                resolved_mode == ArmControlMode.INTELLIGENT.value
                and voice_state == "speaking"
            )
            self._set_voice_speaking_visual(speaking, animated=True)
            if self._voice_process_active:
                self._set_voice_badge(True, "parle" if voice_state == "speaking" else "écoute")
        self._ensure_voice_agent_state()
        joints = self._controller.get_current_joint_values()
        self._controller.publish_current_joint_state(joints)
        manual = self._arm_mode == ArmControlMode.MANUAL.value
        self._viewer.set_joint_readouts(joints)
        if manual:
            feedback_version = self._controller.get_feedback_version()
            if feedback_version != self._last_feedback_version:
                self._last_feedback_version = feedback_version
                self._control.set_joint_values(joints)
        self._viewer.set_estop_active(self._controller.is_estop())
        self._viewer.set_robot_ok(self._controller.is_robot_ok())

    def _on_program_changed(self) -> None:
        self._viewer.set_trajectory_state("Édité")
        if self._suspend_history:
            return
        self._hist_timer.stop()
        self._hist_timer.start(350)

    def _commit_history_snapshot(self) -> None:
        if self._suspend_history:
            return
        snap = copy.deepcopy(self._blocks.flow().to_program_list())
        if (
            self._history
            and self._history_cursor < len(self._history)
            and self._history[self._history_cursor] == snap
        ):
            return
        self._history = self._history[: self._history_cursor + 1]
        self._history.append(snap)
        self._history_cursor = len(self._history) - 1
        if len(self._history) > 120:
            self._history.pop(0)
            self._history_cursor -= 1

    def _on_undo(self) -> None:
        if self._history_cursor <= 0:
            return
        self._history_cursor -= 1
        self._suspend_history = True
        try:
            self._blocks.flow().load_program_list(
                copy.deepcopy(self._history[self._history_cursor])
            )
        finally:
            self._suspend_history = False

    def _on_redo(self) -> None:
        if self._history_cursor >= len(self._history) - 1:
            return
        self._history_cursor += 1
        self._suspend_history = True
        try:
            self._blocks.flow().load_program_list(
                copy.deepcopy(self._history[self._history_cursor])
            )
        finally:
            self._suspend_history = False

    def _on_blockly_step_progress(self, step_index: int, name: str) -> None:
        self._viewer.set_trajectory_state(f"Pas {step_index} · {name}")

    def _on_program_finished_msg(self, msg: str) -> None:
        self._status.showMessage(msg, 8000)
        low = msg.lower()
        if "error" in low or "erreur" in low:
            self._viewer.set_trajectory_state("Erreur")
        else:
            self._viewer.set_trajectory_state("Terminé")
        self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)

    def _on_new(self) -> None:
        self._suspend_history = True
        try:
            self._blocks.flow().clear_program()
            self._history = [[]]
            self._history_cursor = 0
        finally:
            self._suspend_history = False
        self._current_file = None
        self._status.showMessage("Nouveau programme.")

    def _on_save(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self,
            "Save program",
            str(Path.home() / "dexia_program.json"),
            "Programs (*.json *.xml);;JSON (*.json);;XML (*.xml)",
        )
        if not path:
            return
        program = self._blocks.flow().to_program_list()
        try:
            if path.lower().endswith(".xml"):
                Path(path).write_text(program_list_to_xml(program), encoding="utf-8")
            else:
                save_program_json(path, program)
            self._current_file = path
            self._status.showMessage(f"Saved: {path}")
        except OSError as exc:
            QMessageBox.critical(self, "Error", str(exc))

    def _on_load(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "Load program",
            str(Path.home()),
            "Programs (*.json *.xml);;JSON (*.json);;XML (*.xml)",
        )
        if not path:
            return
        try:
            if path.lower().endswith(".xml"):
                program = program_list_from_xml(Path(path).read_text(encoding="utf-8"))
            else:
                program = load_program_json(path)
            self._suspend_history = True
            try:
                self._blocks.flow().load_program_list(program)
                self._history = [copy.deepcopy(program)]
                self._history_cursor = 0
            finally:
                self._suspend_history = False
            self._current_file = path
            self._status.showMessage(f"Chargé : {path}")
        except Exception as exc:
            QMessageBox.critical(self, "Error", str(exc))

    def _on_run(self) -> None:
        if self._controller.is_estop():
            QMessageBox.warning(self, "Exécution", "Réinitialisez l'arrêt d'urgence d'abord.")
            return
        if not self._ros_ok and not self._controller.serial_bridge.is_open:
            self._status.showMessage(
                "SIM MODE : pour le bras réel, source install/setup.bash, lancez "
                "dexia_real_pickplace, puis redémarrez l'app — ou connectez le port série dans Pilotage.",
                8000,
            )
        self._controller.clear_stop()
        self._set_status_chip("RUNNING", True)
        self._viewer.set_trajectory_state("En cours…")

        def start_runner(json_str: str) -> None:
            try:
                import json

                try:
                    raw = json.loads(json_str) if json_str else []
                except json.JSONDecodeError as exc:
                    self.program_finished.emit(f"Program error: JSON invalide ({exc})")
                    self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)
                    return
                try:
                    current_program = normalize_program(raw)
                except ValueError as exc:
                    self.program_finished.emit(f"Program error: {exc}")
                    self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)
                    return
                if not current_program:
                    self.program_finished.emit("Program error: programme vide.")
                    self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)
                    return

                def current_pose_xyzrpy() -> list[float]:
                    j = self._controller.get_current_joint_values()
                    ee = end_effector_pose_from_resolved_urdf(j)
                    if ee is not None:
                        pos, R = ee
                    else:
                        pos, R = simple_6dof_forward_kinematics(j[:6])
                    roll, pitch, yaw = rotation_matrix_to_rpy(R)
                    return [float(pos[0]), float(pos[1]), float(pos[2]), roll, pitch, yaw]

                def runner() -> None:
                    try:

                        def on_step(i: int, step: dict[str, Any]) -> None:
                            self._blockly_step_progress.emit(i + 1, _short_step_label(step))

                        execute_program(
                            current_program,
                            lambda joints: self._controller.plan_and_execute_joints(
                                joints, 2.5, skip_moveit=True, blocking_hw=True
                            ),
                            lambda p: self._controller.plan_and_execute_pose(p, 3.0),
                            lambda s: self._controller.execute_gripper(s),
                            lambda: self._controller.is_stop_requested() or self._controller.is_estop(),
                            on_step=on_step,
                            get_pose_xyzrpy=current_pose_xyzrpy,
                            on_stop_robot=self._controller.request_stop,
                            get_joints_rad=lambda: self._controller.get_current_joint_values()[:6],
                            on_sim_object=self._viewer.post_simulation_object,
                        )
                        self.program_finished.emit("Program finished successfully.")
                    except Exception as exc:
                        self.program_finished.emit(f"Program error: {exc}")

                self._program_thread = threading.Thread(target=runner, daemon=True)
                self._program_thread.start()
            except Exception as e:
                print(f"Failed to start Blockly program: {e}")

        self._blocks.get_program(start_runner)

    def _on_stop(self) -> None:
        self._controller.request_stop()
        self._viewer.set_trajectory_state("Arrêté")
        self._set_status_chip("STOPPED", False)

    def _on_estop(self) -> None:
        self._controller.set_estop(True)
        self._controller.request_stop()
        self._viewer.set_trajectory_state("E-STOP")
        self._set_status_chip("E-STOP", False)

    def _on_reset_estop(self) -> None:
        self._controller.set_estop(False)
        self._viewer.set_trajectory_state("Inactif")
        self._set_status_chip("READY", True)

    def _on_free_motion(self, joints: list[float]) -> None:
        # Non bloquant UI: déposer la dernière consigne, le thread live l'envoie.
        with self._live_sender_lock:
            self._pending_live_joints = [float(v) for v in joints]
        self._live_sender_event.set()

    def _live_sender_loop(self) -> None:
        while not self._live_sender_stop.is_set():
            self._live_sender_event.wait(timeout=0.05)
            self._live_sender_event.clear()
            if self._live_sender_stop.is_set():
                break
            with self._live_sender_lock:
                joints = self._pending_live_joints
                self._pending_live_joints = None
            if joints:
                try:
                    self._controller.send_live_joint_command(joints, duration_s=0.18)
                except Exception:
                    pass

    def _on_save_position(self) -> None:
        joints = [float(x) for x in self._controller.get_current_joint_values()]
        ee = end_effector_pose_from_resolved_urdf(joints)
        if ee is not None:
            pos, R = ee
        else:
            pos, R = simple_6dof_forward_kinematics(joints[:6])
        roll, pitch, yaw = rotation_matrix_to_rpy(R)
        if self._toolbar.save_mode() == "joints":
            self._blocks.flow().append_block_data(
                {
                    "action": "move",
                    "x": float(pos[0]),
                    "y": float(pos[1]),
                    "z": float(pos[2]),
                }
            )
        else:
            pose = [float(pos[0]), float(pos[1]), float(pos[2]), roll, pitch, yaw]
            self._blocks.flow().append_block_data({"type": "pose", "pose": pose})
        self._set_page_animated(self.PAGE_PROGRAM)
        self._status.showMessage("Mouvement ajouté au programme.")

    def _slot_trajectory_progress(self, idx: int, total: int, pose: list[float]) -> None:
        """Mise à jour UI (fil principal) pendant la lecture trajectoire."""
        self._control.set_joint_values([float(x) for x in pose])
        self._viewer.set_trajectory_state(f"Trajectoire {idx}/{total}")

    @staticmethod
    def _trajectory_poses_almost_equal(a: list[float], b: list[float]) -> bool:
        if len(a) < 7 or len(b) < 7:
            return False
        eps_arm = 2e-3
        eps_g = 5e-5
        for i in range(6):
            if abs(float(a[i]) - float(b[i])) > eps_arm:
                return False
        if abs(float(a[6]) - float(b[6])) > eps_g:
            return False
        return True

    def _on_trajectory_save(self) -> None:
        joints = [float(x) for x in self._controller.get_current_joint_values()]
        while len(joints) < 7:
            joints.append(0.0)
        joints = joints[:7]
        if self._saved_trajectory and self._trajectory_poses_almost_equal(
            joints, self._saved_trajectory[-1]
        ):
            self._status.showMessage(
                "Pose trop proche de la précédente — non ajoutée.",
                3500,
            )
            return
        self._saved_trajectory.append(joints)
        self._control.set_trajectory_pose_count(len(self._saved_trajectory))
        self._status.showMessage(
            f"Pose {len(self._saved_trajectory)} enregistrée — "
            f"{len(self._saved_trajectory)} pose(s) au total.",
            4500,
        )

    def _on_trajectory_clear(self) -> None:
        self._saved_trajectory.clear()
        self._control.set_trajectory_pose_count(0)
        self._status.showMessage("Trajectoire vidée.", 3500)

    def _on_trajectory_play(self) -> None:
        if self._controller.is_estop():
            QMessageBox.warning(
                self,
                "Trajectoire",
                "Réinitialisez l'arrêt d'urgence d'abord.",
            )
            return
        if not self._saved_trajectory:
            QMessageBox.information(self, "Trajectoire", "Aucune pose enregistrée.")
            return
        if self._trajectory_thread is not None and self._trajectory_thread.is_alive():
            self._status.showMessage("Lecture trajectoire déjà en cours.", 3000)
            return
        self._controller.clear_stop()
        self._set_status_chip("RUNNING", True)
        self._viewer.set_trajectory_state("Trajectoire…")
        self._control.set_trajectory_busy(True)

        # Par défaut un peu lent pour une reproduction fluide ; surcharge via variables d'environnement.
        pose_duration_s = float(os.environ.get("DEXIA_TRAJECTORY_POSE_DURATION_S", "3.7"))
        inter_pose_s = float(os.environ.get("DEXIA_TRAJECTORY_INTER_POSE_SEC", "0.58"))

        def runner() -> None:
            try:
                traj = [list(p) for p in self._saved_trajectory]
                for i, pose in enumerate(traj):
                    if self._controller.is_stop_requested() or self._controller.is_estop():
                        break
                    self.trajectory_progress.emit(i + 1, len(traj), pose)
                    time.sleep(0.02)
                    self._controller.plan_and_execute_joints(
                        pose,
                        duration_s=max(0.25, pose_duration_s),
                        skip_moveit=True,
                        blocking_hw=True,
                    )
                    time.sleep(max(0.0, inter_pose_s))
            finally:
                self.trajectory_play_finished.emit()

        self._trajectory_thread = threading.Thread(
            target=runner,
            daemon=True,
            name="dexia-trajectory-play",
        )
        self._trajectory_thread.start()

    def _on_trajectory_play_finished(self) -> None:
        self._control.set_trajectory_busy(False)
        if self._controller.is_stop_requested():
            self._viewer.set_trajectory_state("Trajectoire arrêtée")
        else:
            self._viewer.set_trajectory_state("Trajectoire terminée")
        self._set_status_chip("ROS READY" if self._ros_ok else "SIM MODE", self._ros_ok)

    def _on_theme_changed(self, mode: str) -> None:
        persist_theme_mode(mode)
        qapp = None
        try:
            from PySide6.QtWidgets import QApplication

            qapp = QApplication.instance()
        except Exception:
            qapp = None
        if qapp is not None:
            qapp.setStyleSheet(dexia_app_stylesheet(mode))
        self._mode_overlay.sync_caption_for_theme(mode)
        self._apply_intelligent_pick_place_theme(mode)
        self._tracking_panel.apply_theme(mode)
        self._status.showMessage(f"Theme: {mode}", 3000)

    def _on_refresh_ports(self) -> None:
        self._control.set_ports(SerialArduinoBridge.list_ports())
        self._status.showMessage("Ports série actualisés.")

    def _on_serial_connect(self, port: str, baud: int) -> None:
        ok = self._controller.serial_bridge.connect(port, baud)
        if ok:
            detail = f"{port} @ {baud} baud"
            self._status.showMessage(f"Série : {detail} — interface prête (type studio).")
            self._toolbar.set_connection_status(f"Connecté · {port}", True)
            self._viewer.set_serial_connection(True, detail)
            self._control.set_serial_link_active(True, detail)
            self._viewer.set_trajectory_state("Prêt (série)")
            self._set_status_chip("HW LINK", True)
        else:
            QMessageBox.warning(
                self,
                "Série",
                self._controller.serial_bridge.last_error or "Échec de la connexion.",
            )

    def _on_serial_disconnect(self) -> None:
        self._controller.serial_bridge.disconnect()
        self._status.showMessage("Série déconnectée.")
        self._toolbar.set_connection_status("Non connecté", False)
        self._viewer.set_serial_connection(False)
        self._control.set_serial_link_active(False)
        self._viewer.set_trajectory_state("Inactif")
        self._set_status_chip("OFFLINE", False)

    def closeEvent(self, event) -> None:  # noqa: N802
        self._intel_camera_stop()
        self._timer.stop()
        self._hist_timer.stop()
        self._tracking_panel.stop()
        self._live_sender_stop.set()
        self._live_sender_event.set()
        if self._live_sender_thread.is_alive():
            self._live_sender_thread.join(timeout=0.25)
        self._voice_watchdog.stop()
        self._stop_intelligent_ros_stack()
        self._intel_stack_synced_for_mode = None
        self._stop_voice_agent()
        self._controller.stop()
        self._controller.shutdown_ros()
        super().closeEvent(event)


def apply_app_theme(app) -> None:
    """Apply saved DeXia theme (dark/light)."""
    app.setStyle("Fusion")
    app.setStyleSheet(dexia_app_stylesheet(saved_theme_mode()))


# Compatibilité avec les anciens imports
apply_dark_theme = apply_app_theme
