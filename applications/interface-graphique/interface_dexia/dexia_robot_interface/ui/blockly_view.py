"""Programmation par blocs Blockly (Web) — interface débutant, export JSON {action: ...}."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Callable

from PySide6.QtCore import QEventLoop, QTimer, Signal, QUrl
from PySide6.QtWidgets import QFrame, QHBoxLayout, QLabel, QVBoxLayout, QWidget

from dexia_robot_interface.ui.widgets_modern import PrimaryButton

try:
    from PySide6.QtWebEngineCore import QWebEngineSettings
    from PySide6.QtWebEngineWidgets import QWebEngineView

    _HAS_WEBENGINE = True
except ImportError:
    QWebEngineView = None  # type: ignore[misc, assignment]
    QWebEngineSettings = None  # type: ignore[misc, assignment]
    _HAS_WEBENGINE = False

_HTML_PATH = Path(__file__).resolve().parent / "blockly_workspace.html"


def _legacy_step_to_action(step: dict[str, Any]) -> dict[str, Any] | None:
    """Convertit d’anciens pas {type: ...} vers le format Blockly {action: ...}."""
    if step.get("action"):
        out = dict(step)
        if out.get("action") == "repeat" and isinstance(out.get("steps"), list):
            inner: list[dict[str, Any]] = []
            for s in out["steps"]:
                if isinstance(s, dict):
                    c = _legacy_step_to_action(s)
                    if c:
                        inner.append(c)
            out["steps"] = inner
        return out
    t = str(step.get("type", ""))
    if t == "wait":
        return {"action": "wait", "time": float(step.get("duration", 1.0))}
    if t == "gripper":
        st = str(step.get("state", "open")).lower()
        return {"action": "open_gripper" if st == "open" else "close_gripper"}
    if t in ("pose", "move_pose"):
        p = step.get("pose")
        if isinstance(p, list) and len(p) >= 3:
            return {"action": "move", "x": float(p[0]), "y": float(p[1]), "z": float(p[2])}
        return {"action": "move", "x": 0.2, "y": 0.0, "z": 0.15}
    if t in ("move", "move_joints"):
        return {"action": "home_position"}
    if t == "loop":
        inner_raw = step.get("steps") or []
        inner = []
        if isinstance(inner_raw, list):
            for s in inner_raw:
                if isinstance(s, dict):
                    c = _legacy_step_to_action(s)
                    if c:
                        inner.append(c)
        return {"action": "repeat", "count": int(step.get("count", 2)), "steps": inner}
    return None


def _normalize_program_for_blockly(program: list[dict[str, Any]]) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for step in program:
        if not isinstance(step, dict):
            continue
        c = _legacy_step_to_action(step)
        if c:
            out.append(c)
    return out


class _BlocklyFlowFacade:
    """Même surface que l’ancien flow() pour main_window (undo, sauvegarde, etc.)."""

    def __init__(self, panel: "BlocklyProgrammingPanel") -> None:
        self._p = panel

    def to_program_list(self) -> list[dict[str, Any]]:
        return self._p._sync_get_program_list()

    def load_program_list(self, program: list[dict[str, Any]]) -> None:
        norm = _normalize_program_for_blockly([dict(s) for s in program])
        self._p._sync_load_program(norm)

    def clear_program(self) -> None:
        self._p._sync_run_js("if(window.clearBlocklyWorkspace) clearBlocklyWorkspace();")

    def append_block_data(self, data: dict[str, Any]) -> None:
        step = _legacy_step_to_action(dict(data))
        if step:
            self._p._sync_append_step(step)

    def add_block_from_kind(self, kind: str) -> None:
        k = str(kind).lower().replace(" ", "_")
        preset: dict[str, Any] | None = {
            "move_pose": {"action": "move", "x": 0.2, "y": 0.0, "z": 0.15},
            "move_joints": {"action": "home_position"},
            "gripper_open": {"action": "open_gripper"},
            "gripper_close": {"action": "close_gripper"},
            "wait": {"action": "wait", "time": 1.0},
        }.get(k)
        if preset:
            self._p._sync_append_step(preset)


class BlocklyProgrammingPanel(QWidget):
    program_changed = Signal()
    run_program_requested = Signal()

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("BlockProgrammingPanel")
        self._flow = _BlocklyFlowFacade(self)
        self._last_sig = ""
        self._poll = QTimer(self)
        self._poll.setInterval(450)
        self._poll.timeout.connect(self._poll_workspace)

        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(8)

        header = QFrame()
        header.setObjectName("SurfaceCard")
        hl = QHBoxLayout(header)
        hl.setContentsMargins(12, 10, 12, 10)
        title = QLabel("Programmation par blocs")
        title.setObjectName("SectionTitle")
        hint = QLabel(
            "Glissez les blocs depuis la boîte à outils. Chaque bloc produit une commande JSON "
            "(« action »). Le bouton Exécuter ci-contre, ▶ dans la barre ou « Exécuter le programme » "
            "dans Pilotage lance le même script sur le bras (MoveIt / ROS 2 ou série), dans l’ordre des blocs. "
            "Joints : angles en degrés ; Objets (simu) : primitives dans la vue 3D locale (après « Lancer 3D »)."
        )
        hint.setObjectName("SectionHint")
        hint.setWordWrap(True)
        box = QVBoxLayout()
        box.addWidget(title)
        box.addWidget(hint)
        hl.addLayout(box, 1)
        self._btn_run = PrimaryButton("Exécuter")
        self._btn_run.setObjectName("PrimaryBtn")
        self._btn_run.setToolTip("Lancer le programme Blockly sur le robot (identique à ▶).")
        self._btn_run.clicked.connect(self.run_program_requested.emit)
        hl.addWidget(self._btn_run, 0)
        root.addWidget(header, 0)

        if not _HAS_WEBENGINE or QWebEngineView is None:
            err = QLabel(
                "Qt WebEngine est requis pour Blockly.\n"
                "Installez le paquet : pip install PySide6-Addons\n"
                "(ou le module Qt WebEngine de votre distribution)."
            )
            err.setObjectName("SectionHint")
            err.setWordWrap(True)
            root.addWidget(err, 1)
            self._view = None
            return

        self._view = QWebEngineView()
        self._view.setObjectName("BlocklyWebView")
        if QWebEngineSettings is not None:
            s = self._view.settings()
            s.setAttribute(QWebEngineSettings.WebAttribute.LocalContentCanAccessFileUrls, True)
            s.setAttribute(QWebEngineSettings.WebAttribute.JavascriptEnabled, True)
        root.addWidget(self._view, 1)

        self._view.loadFinished.connect(self._on_load_finished)
        url = QUrl.fromLocalFile(str(_HTML_PATH))
        self._view.load(url)

    def flow(self) -> _BlocklyFlowFacade:
        return self._flow

    def get_program(self, callback: Callable[[str], None]) -> None:
        """Compatibilité main_window : fournit une chaîne JSON (liste de pas)."""

        def _wrap(raw: object) -> None:
            if raw is None:
                callback("[]")
            else:
                callback(str(raw))

        if self._view is None:
            callback("[]")
            return
        self._view.page().runJavaScript("typeof getProgramJSON === 'function' ? getProgramJSON() : '[]'", _wrap)

    def _on_load_finished(self, ok: bool) -> None:
        if ok and self._view is not None:
            self._poll.start()
            self.program_changed.emit()

    def _poll_workspace(self) -> None:
        if self._view is None:
            return

        def _cmp(s: object) -> None:
            sig = s if isinstance(s, str) else ""
            if sig != self._last_sig:
                self._last_sig = sig
                self.program_changed.emit()

        self._view.page().runJavaScript("typeof getProgramJSON === 'function' ? getProgramJSON() : '[]'", _cmp)

    def _sync_run_js(self, js: str) -> None:
        if self._view is None:
            return
        loop = QEventLoop()
        self._view.page().runJavaScript(js, lambda *_: loop.quit())
        loop.exec()

    def _sync_get_program_list(self) -> list[dict[str, Any]]:
        if self._view is None:
            return []
        loop = QEventLoop()
        out: list[dict[str, Any]] = []

        def _done(raw: object) -> None:
            nonlocal out
            try:
                out = json.loads(str(raw or "[]"))
                if not isinstance(out, list):
                    out = []
            except json.JSONDecodeError:
                out = []
            loop.quit()

        self._view.page().runJavaScript("typeof getProgramJSON === 'function' ? getProgramJSON() : '[]'", _done)
        loop.exec()
        return [dict(x) for x in out if isinstance(x, dict)]

    def _sync_load_program(self, program: list[dict[str, Any]]) -> None:
        if self._view is None:
            return
        payload = json.dumps(program)
        js = f"if(window.loadProgramJSON) loadProgramJSON({json.dumps(payload)});"
        self._sync_run_js(js)
        self.program_changed.emit()

    def _sync_append_step(self, step: dict[str, Any]) -> None:
        if self._view is None:
            return
        payload = json.dumps(step)
        js = f"if(window.appendProgramStepJSON) appendProgramStepJSON({json.dumps(payload)});"
        self._sync_run_js(js)
        self.program_changed.emit()
