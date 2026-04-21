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

from PySide6.QtCore import QEventLoop, QTimer
from PySide6.QtGui import QSurfaceFormat
from PySide6.QtWidgets import QApplication

from dexia_robot_interface.ui.main_window import MainWindow, apply_app_theme


def main() -> int:
    force_x11 = os.environ.get("DEXIA_FORCE_X11", "").strip().lower() in {"1", "true", "yes", "on"}
    allow_wayland = os.environ.get("DEXIA_ALLOW_WAYLAND", "").strip().lower() in {"1", "true", "yes", "on"}
    if force_x11 or (
        not allow_wayland
        and "QT_QPA_PLATFORM" not in os.environ
        and sys.platform.startswith("linux")
        and bool(os.environ.get("DISPLAY"))
    ):
        os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
    os.environ.setdefault("QT_LOGGING_RULES", "qt.qpa.*=false")
    _gl_fmt = QSurfaceFormat()
    _gl_fmt.setDepthBufferSize(24)
    _gl_fmt.setStencilBufferSize(8)
    # Lissage des bords du maillage (style interface pro type Niryo).
    _gl_fmt.setSamples(4)
    QSurfaceFormat.setDefaultFormat(_gl_fmt)
    app = QApplication(sys.argv)
    apply_app_theme(app)
    win = MainWindow()
    win.showFullScreen()
    # Rendu initial + layout barre d’outils avant le splash (plus fiable que showEvent seul).
    app.processEvents(QEventLoop.ProcessEventsFlag.AllEvents)

    def _start_startup_splash() -> None:
        import traceback

        try:
            from dexia_robot_interface.ui.launch_splash import launch_splash_disabled, schedule_launch_splash

            if launch_splash_disabled():
                print(
                    "[DeXia] Splash d’accueil ignoré : DEXIA_SKIP_LAUNCH_SPLASH est actif dans ce terminal.\n"
                    "        Réactive-le avec :  unset DEXIA_SKIP_LAUNCH_SPLASH\n"
                    "        ou bien :          export DEXIA_SKIP_LAUNCH_SPLASH=0",
                    file=sys.stderr,
                    flush=True,
                )
                return
            win._toolbar.brand_logo_label().hide()
            schedule_launch_splash(win, win._toolbar.brand_logo_label(), delay_ms=0)
        except Exception:
            traceback.print_exc()

    QTimer.singleShot(0, _start_startup_splash)
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
