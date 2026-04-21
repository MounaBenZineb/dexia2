"""Fenêtre principale DeXia — disposition type studio robot (clair, barre marine, rail gauche)."""

from __future__ import annotations

import copy
import threading
from pathlib import Path
from typing import Optional

from PySide6.QtCore import QEvent, QTimer, Qt, Signal
from PySide6.QtGui import QIcon, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QDialog,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QScrollArea,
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
from dexia_robot_interface.robot.robot_controller import DexiaRobotController
from dexia_robot_interface.robot.serial_comm import SerialArduinoBridge
from dexia_robot_interface.robot.trajectory_manager import execute_program, load_program_json, save_program_json
from dexia_robot_interface.ui.add_position_dialog import AddPositionBlockDialog
from dexia_robot_interface.ui.block_programming import BlockProgrammingPanel
from dexia_robot_interface.ui.control_panel import ControlPanel
from dexia_robot_interface.ui.left_nav_rail import LeftNavRail
from dexia_robot_interface.ui.robot_viewer import RobotViewerPanel
from dexia_robot_interface.ui.top_toolbar import TopToolbar
from dexia_robot_interface.ui.workspace_monitor_splitter import WorkspaceMonitorSplitter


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
"""


def _placeholder_page(title: str, body: str) -> QWidget:
    from dexia_robot_interface.ui.theme import dexia_logo_pixmap

    w = QWidget()
    w.setObjectName("DexiaPlaceholderPage")
    v = QVBoxLayout(w)
    v.setContentsMargins(40, 36, 40, 36)
    v.setSpacing(20)
    head = QHBoxLayout()
    head.setSpacing(16)
    pix = dexia_logo_pixmap(52)
    if pix is not None:
        logo = QLabel()
        logo.setPixmap(pix)
        head.addWidget(logo)
    t = QLabel(title)
    t.setStyleSheet("color: #272767; font-size: 22px; font-weight: 800; letter-spacing: 3px;")
    head.addWidget(t)
    head.addStretch(1)
    v.addLayout(head)
    b = QLabel(body)
    b.setWordWrap(True)
    b.setStyleSheet("color: #212121; font-size: 14px;")
    v.addWidget(b)
    v.addStretch(1)
    return w


class MainWindow(QMainWindow):
    """Notification fin de programme (thread-safe)."""

    program_finished = Signal(str)

    PAGE_ARM = 0
    PAGE_BLOCKS = 1
    PAGE_HOME = 2
    PAGE_VISION = 3
    PAGE_SETTINGS = 4
    PAGE_TOOLS = 5

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("DeXia Robotics Interface")
        self.setWindowFlags(self.windowFlags() | Qt.WindowType.FramelessWindowHint)
        self.resize(1480, 920)
        _ico = Path(__file__).resolve().parent / "image" / "DEXIA.png"
        if _ico.is_file():
            self.setWindowIcon(QIcon(str(_ico)))

        self._controller = DexiaRobotController()
        self._ros_ok = self._controller.init_ros()
        # Do not publish /robot_description from here: robot_state_publisher (bundled with embedded
        # RViz) already latches the same topic; a second publisher causes flicker / wrong model.
        self._program_thread: Optional[threading.Thread] = None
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

        self._toolbar = TopToolbar()
        tb = self.addToolBar("Main")
        tb.setObjectName("MainToolBar")
        tb.setMovable(False)
        tb.setFloatable(False)
        tb.setContentsMargins(0, 0, 0, 0)
        tb.addWidget(self._toolbar)

        central = QWidget()
        self.setCentralWidget(central)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)

        body = QHBoxLayout()
        body.setContentsMargins(0, 0, 0, 0)
        body.setSpacing(0)

        self._nav = LeftNavRail()
        self._stack = QStackedWidget()

        self._control_scroll = QScrollArea()
        self._control_scroll.setWidgetResizable(True)
        self._control_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._control_scroll.setMinimumWidth(320)
        self._control = ControlPanel()
        self._control_scroll.setWidget(self._control)
        self._stack.addWidget(self._control_scroll)

        from dexia_robot_interface.ui.blockly_view import BlocklyProgrammingPanel
        self._blocks = BlocklyProgrammingPanel()
        self._stack.addWidget(self._blocks)

        self._stack.addWidget(
            _placeholder_page(
                "Accueil",
                "Bienvenue dans DeXia — interface de commande robot 6 axes.\n"
                "Le premier icône ouvre la commande bras (style studio). Les blocs : programmation par blocs.",
            )
        )

        self._stack.addWidget(
            _placeholder_page(
                "Vision",
                "Paramètres caméra et espaces de travail — à connecter à votre pipeline vision.",
            )
        )
        self._stack.addWidget(
            _placeholder_page(
                "Paramètres",
                "Configuration réseau, robot et outils — à étendre selon vos besoins.",
            )
        )
        self._stack.addWidget(
            _placeholder_page(
                "Outils",
                "Maintenance et utilitaires.",
            )
        )

        splitter = WorkspaceMonitorSplitter()
        splitter.addWidget(self._stack)
        self._viewer = RobotViewerPanel()
        splitter.addWidget(self._viewer)
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 6)
        self._splitter = splitter
        self._split_initial_done = False

        body.addWidget(self._nav)
        body.addWidget(splitter, 1)

        outer.addLayout(body)

        self._status = QStatusBar()
        self.setStatusBar(self._status)

        self._wire()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._refresh_telemetry)
        self._timer.start(50)

        self._control.set_ports(SerialArduinoBridge.list_ports())
        self._viewer.set_robot_ok(True)
        self._viewer.set_estop_active(False)
        self._viewer.set_trajectory_state("Inactif" if not self._ros_ok else "ROS 2 / bridge")
        self._toolbar.set_connection_status("Non connecté", False)
        self._toolbar.sync_window_chrome_state(False)

        self._nav.page_changed.connect(self._stack.setCurrentIndex)

        if self._ros_ok:
            self._status.showMessage("ROS 2 actif (optionnel).")
        else:
            self._status.showMessage("Mode simulation / série — ROS 2 non détecté.")

    def _apply_initial_split_once(self) -> None:
        """Premier cadrage seulement — ne pas écraser le redimensionnement manuel du splitter."""
        if self._split_initial_done:
            return
        self._split_initial_done = True
        total = max(400, int(self._splitter.width()))
        left = max(int(total * 0.20), int(total * 0.38))
        right = max(int(total * 0.20), total - left)
        self._splitter.setSizes([left, right])

    def showEvent(self, event) -> None:  # noqa: N802
        super().showEvent(event)
        QTimer.singleShot(0, self._apply_initial_split_once)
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
        w = max(2, int(self._splitter.width()))
        m = max(160, int(w * 0.20))
        self._stack.setMinimumWidth(m)
        self._viewer.setMinimumWidth(m)

    def _wire(self) -> None:
        self._toolbar.new_clicked.connect(self._on_new)
        self._toolbar.save_clicked.connect(self._on_save)
        self._toolbar.load_clicked.connect(self._on_load)
        self._toolbar.undo_clicked.connect(self._on_undo)
        self._toolbar.redo_clicked.connect(self._on_redo)
        self._toolbar.run_clicked.connect(self._on_run)
        self._toolbar.stop_clicked.connect(self._on_stop)
        self._toolbar.estop_clicked.connect(self._on_estop)
        self._toolbar.help_clicked.connect(self._on_help)
        self._toolbar.add_position_clicked.connect(self._on_add_position_block)
        self._toolbar.unit_changed.connect(self._on_angle_unit)
        self._toolbar.language_changed.connect(self._on_language)
        self._toolbar.disconnect_requested.connect(self._on_serial_disconnect)
        self._toolbar.refresh_ports_requested.connect(self._on_refresh_ports)
        self._toolbar.window_minimize_clicked.connect(self._on_window_minimize)
        self._toolbar.window_toggle_max_clicked.connect(self._on_window_toggle_maximize)
        self._toolbar.window_close_clicked.connect(self._on_window_close)
        self.program_finished.connect(self._on_program_finished_msg)

        QShortcut(QKeySequence.StandardKey.Undo, self, self._on_undo)
        QShortcut(QKeySequence.StandardKey.Redo, self, self._on_redo)

        self._blocks.program_changed.connect(self._on_program_changed)
        self._control.joints_changed.connect(self._on_free_motion)
        self._control.connect_serial_clicked.connect(self._on_serial_connect)
        self._control.disconnect_serial_clicked.connect(self._on_serial_disconnect)
        self._control.refresh_serial_ports_clicked.connect(self._on_refresh_ports)
        self._control.free_motion_toggled.connect(self._viewer.set_learning_ui)
        self._control.save_position_clicked.connect(self._on_save_position)

        self._control.home_clicked.connect(self._on_home)
        self._control.move_axes_clicked.connect(self._on_move_axes)
        self._control.cancel_clicked.connect(self._on_stop)
        self._control.capture_clicked.connect(self._on_capture_robot)

        self._viewer.reset_estop_clicked.connect(self._on_reset_estop)
        self._viewer.save_pose_clicked.connect(self._on_save_position)
        self._viewer.learning_mode_toggled.connect(self._control.set_free_motion_ui)
        self._viewer.connect_stop_to(self._on_stop)

    def _on_window_minimize(self) -> None:
        self.showMinimized()

    def _on_window_toggle_maximize(self) -> None:
        if self.isFullScreen():
            self.showNormal()
            self.showMaximized()
        elif self.isMaximized():
            self.showNormal()
        else:
            self.showMaximized()

    def _on_window_close(self) -> None:
        self.close()

    def _on_help(self) -> None:
        QMessageBox.information(
            self,
            "Help — DeXia",
            "<b>FILE</b> — New / Save / Open program (JSON or XML).<br/>"
            "<b>Undo / Redo</b> — Ctrl+Z / Ctrl+Shift+Z.<br/>"
            "<b>Play / Stop</b> — Run or stop the workspace program.<br/>"
            "<b>Joints / Pose</b> — Mode used when adding a position block from the robot view.<br/>"
            "<b>···</b> — Angle units (RAD/DEG) and interface language.<br/>"
            "<b>+ POSITION</b> — Insert Move joints / Move pose from current state or a preset.<br/>"
            "<b>Workspace</b> — Center, zoom, trash (Delete key).<br/><br/>"
            "See README.md for full documentation.",
        )

    def _on_home(self) -> None:
        zeros = [0.0] * 7
        self._control.set_joint_values(zeros)
        self._controller.plan_and_execute_joints(zeros, duration_s=2.0)

    def _on_move_axes(self) -> None:
        j = self._control.get_joint_values()
        self._controller.plan_and_execute_joints(j, duration_s=2.5)

    def _on_capture_robot(self) -> None:
        j = self._controller.get_current_joint_values()
        self._control.set_joint_values(j)

    def _refresh_telemetry(self) -> None:
        joints = self._controller.get_current_joint_values()
        self._controller.publish_current_joint_state(joints)
        self._viewer.set_joint_readouts(joints)
        self._viewer.set_estop_active(self._controller.is_estop())
        self._viewer.set_robot_ok(self._controller.is_robot_ok())
        feedback_version = self._controller.get_feedback_version()
        if feedback_version != self._last_feedback_version:
            self._last_feedback_version = feedback_version
            self._control.set_joint_values(joints)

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
        self._toolbar.set_undo_enabled(self._history_cursor > 0)
        self._toolbar.set_redo_enabled(self._history_cursor < len(self._history) - 1)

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
        self._toolbar.set_undo_enabled(self._history_cursor > 0)
        self._toolbar.set_redo_enabled(self._history_cursor < len(self._history) - 1)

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
        self._toolbar.set_undo_enabled(self._history_cursor > 0)
        self._toolbar.set_redo_enabled(self._history_cursor < len(self._history) - 1)

    def _on_program_finished_msg(self, msg: str) -> None:
        self._status.showMessage(msg, 8000)
        low = msg.lower()
        if "error" in low or "erreur" in low:
            self._viewer.set_trajectory_state("Erreur")
        else:
            self._viewer.set_trajectory_state("Terminé")

    def _on_add_position_block(self) -> None:
        from dexia_robot_interface.ui import studio_block_kinds as sbk
        from dexia_robot_interface.ui.block_programming import default_block_dict

        dlg = AddPositionBlockDialog(self, saved_pose_names=["home", "rest", "custom"])
        if dlg.exec() != QDialog.DialogCode.Accepted:
            return
        p = dlg.result_payload()
        bt = str(p.get("block_type", "move_joints"))
        src = str(p.get("source", "current"))
        if src == "current":
            joints = [float(x) for x in self._controller.get_current_joint_values()]
            if bt == "move_joints":
                # Program MOVE expects 6 arm joints; gripper is handled separately.
                self._blocks.flow().append_block_data({"type": "move", "joints": joints[:6]})
            else:
                ee = end_effector_pose_from_resolved_urdf(joints)
                if ee is not None:
                    pos, R = ee
                else:
                    pos, R = simple_6dof_forward_kinematics(joints[:6])
                roll, pitch, yaw = rotation_matrix_to_rpy(R)
                pose = [
                    float(pos[0]),
                    float(pos[1]),
                    float(pos[2]),
                    roll,
                    pitch,
                    yaw,
                ]
                self._blocks.flow().append_block_data({"type": "pose", "pose": pose})
        else:
            pid = str(p.get("saved_pose_id", "home"))
            presets: dict[str, list[float]] = {
                "home": [0.0] * 6,
                "rest": [0.0] * 6,
                "custom": [0.0] * 6,
            }
            if bt == "move_joints":
                self._blocks.flow().append_block_data(
                    {"type": "move", "joints": presets.get(pid, [0.0] * 6)}
                )
            else:
                d = sbk.default_payload("mov_saved_pose")
                if d is None:
                    d = default_block_dict("move_pose")
                else:
                    d = dict(d)
                    d["pose_id"] = pid.lower()
                self._blocks.flow().append_block_data(d)
        self._nav.set_active_index(self.PAGE_BLOCKS)
        self._status.showMessage("Position block added to the workspace.")

    def _on_new(self) -> None:
        self._suspend_history = True
        try:
            self._blocks.flow().clear_program()
            self._history = [[]]
            self._history_cursor = 0
        finally:
            self._suspend_history = False
        self._current_file = None
        self._toolbar.set_undo_enabled(False)
        self._toolbar.set_redo_enabled(False)
        self._status.showMessage("New program.")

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
            self._toolbar.set_undo_enabled(False)
            self._toolbar.set_redo_enabled(False)
            self._status.showMessage(f"Loaded: {path}")
        except Exception as exc:
            QMessageBox.critical(self, "Error", str(exc))

    def _on_run(self) -> None:
        if self._controller.is_estop():
            QMessageBox.warning(self, "Exécution", "Réinitialisez l'arrêt d'urgence d'abord.")
            return
        self._controller.clear_stop()
        program = self._blocks.flow().to_program_list()
        self._viewer.set_trajectory_state("En cours…")

        def start_runner(json_str: str) -> None:
            try:
                import json
                # On convertit le JSON de Blockly en liste Python
                current_program = json.loads(json_str) if json_str else []
                if not current_program:
                    return
                
                def runner() -> None:
                    try:
                        execute_program(
                            current_program,
                            lambda j: self._controller.plan_and_execute_joints(j, 2.5),
                            lambda p: self._controller.plan_and_execute_pose(p, 3.0),
                            lambda s: self._controller.execute_gripper(s),
                            lambda: self._controller.is_stop_requested() or self._controller.is_estop(),
                            on_step=None,
                        )
                        self.program_finished.emit("Program finished successfully.")
                    except Exception as exc:
                        self.program_finished.emit(f"Program error: {exc}")

                self._program_thread = threading.Thread(target=runner, daemon=True)
                self._program_thread.start()
            except Exception as e:
                print(f"Failed to start Blockly program: {e}")

        # On lance la récupération asynchrone depuis Blockly
        self._blocks.get_program(start_runner)

    def _on_stop(self) -> None:
        self._controller.request_stop()
        self._viewer.set_trajectory_state("Arrêté")

    def _on_estop(self) -> None:
        self._controller.set_estop(True)
        self._controller.request_stop()
        self._viewer.set_trajectory_state("E-STOP")

    def _on_reset_estop(self) -> None:
        self._controller.set_estop(False)
        self._viewer.set_trajectory_state("Inactif")

    def _on_free_motion(self, joints: list[float]) -> None:
        self._controller.send_live_joint_command(joints, duration_s=0.18)

    def _on_save_position(self) -> None:
        joints = [float(x) for x in self._controller.get_current_joint_values()]
        if self._toolbar.save_mode() == "joints":
            # Keep program format consistent with executor (6 revolute joints).
            self._blocks.flow().append_block_data({"type": "move", "joints": joints[:6]})
        else:
            ee = end_effector_pose_from_resolved_urdf(joints)
            if ee is not None:
                pos, R = ee
            else:
                pos, R = simple_6dof_forward_kinematics(joints[:6])
            roll, pitch, yaw = rotation_matrix_to_rpy(R)
            pose = [float(pos[0]), float(pos[1]), float(pos[2]), roll, pitch, yaw]
            self._blocks.flow().append_block_data({"type": "pose", "pose": pose})
        self._nav.set_active_index(self.PAGE_BLOCKS)
        self._status.showMessage("Position block added (robot top button).")

    def _on_angle_unit(self, unit: str) -> None:
        self._angle_unit = unit
        label = "Radians" if unit == "rad" else "Degrés"
        self._status.showMessage(f"Unités d’angle : {label}.")

    def _on_language(self, code: str) -> None:
        self._ui_language = code
        self._status.showMessage(f"Langue : {code.upper()} (à relier aux traductions si besoin).")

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

    def closeEvent(self, event) -> None:  # noqa: N802
        self._controller.stop()
        self._controller.shutdown_ros()
        super().closeEvent(event)


def apply_app_theme(app) -> None:
    """Thème DEXIA : charte Imperial Blue / Bright Amber / Porcelain."""
    app.setStyle("Fusion")
    app.setStyleSheet(DEXIA_STYLE_QSS)


# Compatibilité avec les anciens imports
apply_dark_theme = apply_app_theme
