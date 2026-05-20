#!/usr/bin/env python3
"""DeXia Robotics Interface — entry point."""

from __future__ import annotations

import os
import sys
from pathlib import Path

# Allow running as `python dexia_robot_interface/main.py` by adding repo root to path.
_ROOT = Path(__file__).resolve().parent.parent
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))


def _parse_env_file(path: Path) -> dict[str, str]:
    """Parse KEY=VALUE lines (optional export prefix, # comments). No python-dotenv dependency."""
    out: dict[str, str] = {}
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return out
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("export "):
            line = line[7:].strip()
        if "=" not in line:
            continue
        key, _, val = line.partition("=")
        key = key.strip()
        if not key:
            continue
        val = val.strip()
        if len(val) >= 2 and val[0] == val[-1] and val[0] in "\"'":
            val = val[1:-1]
        out[key] = val
    return out


def _load_dot_env_files() -> None:
    """
    Load .env then .env.local from interface_dexia/.
    - .env : remplit seulement les clés absentes de l'environnement.
    - .env.local : écrase toujours les clés qu'il définit (priorité locale sur le shell).
    """
    env_path = _ROOT / ".env"
    local_path = _ROOT / ".env.local"
    if env_path.is_file():
        for k, v in _parse_env_file(env_path).items():
            if k not in os.environ:
                os.environ[k] = v
    if local_path.is_file():
        for k, v in _parse_env_file(local_path).items():
            os.environ[k] = v


def _prepend_path_var(name: str, directory: str) -> None:
    prev = os.environ.get(name, "").strip()
    if not prev:
        os.environ[name] = directory
        return
    parts = [p for p in prev.split(os.pathsep) if p]
    if directory in parts:
        return
    os.environ[name] = f"{directory}{os.pathsep}{prev}"


def _ensure_qt_runtime_paths() -> None:
    """Point Qt at PySide6's bundled libs + plugins (fixes failed platform plugin load on Linux)."""
    if os.environ.get("DEXIA_SKIP_QT_PLUGIN_PATH", "").strip().lower() in {"1", "true", "yes", "on"}:
        return
    try:
        import PySide6
    except ImportError:
        return
    base = Path(PySide6.__file__).resolve().parent
    qt_lib = base / "Qt" / "lib"
    if qt_lib.is_dir():
        _prepend_path_var("LD_LIBRARY_PATH", str(qt_lib))
    plugins = base / "Qt" / "plugins"
    if plugins.is_dir():
        _prepend_path_var("QT_PLUGIN_PATH", str(plugins))
        platforms = plugins / "platforms"
        if platforms.is_dir():
            _prepend_path_var("QT_QPA_PLATFORM_PLUGIN_PATH", str(platforms))
    qml = base / "Qt" / "qml"
    if qml.is_dir() and not os.environ.get("QML2_IMPORT_PATH", "").strip():
        os.environ["QML2_IMPORT_PATH"] = str(qml)


_ensure_qt_runtime_paths()

from PySide6.QtCore import QEventLoop, Qt, QTimer
from PySide6.QtGui import QGuiApplication, QIcon, QSurfaceFormat
from PySide6.QtWidgets import QApplication, QStyleFactory


def main() -> int:
    _load_dot_env_files()
    # Réduit les crashs DBus / QSpi (Linux) — sans effet sur le rendu.
    os.environ.setdefault("QT_ACCESSIBILITY", "0")
    force_x11 = os.environ.get("DEXIA_FORCE_X11", "").strip().lower() in {"1", "true", "yes", "on"}
    allow_wayland = os.environ.get("DEXIA_ALLOW_WAYLAND", "").strip().lower() in {"1", "true", "yes", "on"}
    has_disp = bool(os.environ.get("DISPLAY", "").strip())
    has_wl = bool(os.environ.get("WAYLAND_DISPLAY", "").strip())
    if "QT_QPA_PLATFORM" not in os.environ and sys.platform.startswith("linux"):
        # Par défaut : XCB (souvent via XWayland) — QtWebEngine + OpenGL segfaultent souvent en Wayland natif
        # quand DISPLAY et WAYLAND_DISPLAY sont tous deux définis (GNOME).
        if force_x11 and has_disp:
            os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
        elif allow_wayland and has_wl and not has_disp:
            os.environ.setdefault("QT_QPA_PLATFORM", "wayland")
        elif has_disp:
            os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
        elif has_wl:
            os.environ.setdefault("QT_QPA_PLATFORM", "wayland")
    _qt_rules = os.environ.get("QT_LOGGING_RULES", "").strip()
    _qt_parts = [p.strip() for p in _qt_rules.split(";") if p.strip()]

    def _qt_rule_missing(keyword: str) -> bool:
        return not any(keyword in p for p in _qt_parts)

    if _qt_rule_missing("qt.qpa"):
        _qt_parts.append("qt.qpa.*=false")
    if _qt_rule_missing("qt.accessibility"):
        _qt_parts.append("qt.accessibility.*=false")
    os.environ["QT_LOGGING_RULES"] = ";".join(_qt_parts)
    # Réduit les avertissements OpenGL à la fermeture (contexte déjà détruit).
    QApplication.setAttribute(Qt.ApplicationAttribute.AA_ShareOpenGLContexts, True)
    _gl_fmt = QSurfaceFormat()
    _gl_fmt.setDepthBufferSize(24)
    _gl_fmt.setStencilBufferSize(8)
    # MSAA : sur certains pilotes Mesa + Wayland/XWayland → crash au 1er frame ; DEXIA_GL_SAMPLES=0 pour désactiver.
    try:
        _samples = int(os.environ.get("DEXIA_GL_SAMPLES", "4").strip() or "4")
    except ValueError:
        _samples = 4
    _gl_fmt.setSamples(max(0, min(_samples, 8)))
    QSurfaceFormat.setDefaultFormat(_gl_fmt)
    app = QApplication(sys.argv)
    # Importer MainWindow après QApplication : évite segfaults (ordre de chargement
    # des .so ROS / moveit_msgs vs Qt + OpenGL sur certains systèmes).
    from dexia_robot_interface.routes import user_routes
    from dexia_robot_interface.ui.main_window import MainWindow, apply_app_theme, _dexia_window_icon_path

    user_routes.ensure_indexes_and_bootstrap()

    fusion = QStyleFactory.create("Fusion")
    if fusion is not None:
        app.setStyle(fusion)
    apply_app_theme(app)
    _ico_path = _dexia_window_icon_path()
    if _ico_path is not None:
        app.setWindowIcon(QIcon(str(_ico_path)))
    win = MainWindow()
    windowed = os.environ.get("DEXIA_WINDOWED", "").strip().lower() in {"1", "true", "yes", "on"}
    if windowed:
        win.resize(1480, 920)
        win.show()
    else:
        scr = QGuiApplication.primaryScreen()
        if scr is not None:
            # Plein écran physique : même surface que le moniteur (indépendamment du WM).
            win.setGeometry(scr.geometry())
        # Certains WM / Wayland ignorent le 1er showFullScreen (overlay, fenêtre sans cadre).
        win.showFullScreen()
        QTimer.singleShot(0, win.showFullScreen)
        QTimer.singleShot(180, win.showFullScreen)
        QTimer.singleShot(420, win.showFullScreen)
    # Rendu initial (splash après connexion, voir MainWindow._schedule_workspace_splash).
    app.processEvents(QEventLoop.ProcessEventsFlag.AllEvents)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
