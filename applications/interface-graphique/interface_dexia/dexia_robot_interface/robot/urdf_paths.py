"""Resolve the default URDF path for DeXia + RViz (same robot as standalone ROS)."""

from __future__ import annotations

import os
from pathlib import Path


def interface_package_dir() -> Path:
    """Directory containing `configs/` and `dexia_robot_interface/` (``interface_dexia``)."""
    return Path(__file__).resolve().parents[2]


def dexia_repo_root() -> Path:
    """Root of the ``dexia_final`` repo clone (contains ``interface_dexia/``, ``image/``, ``src/``)."""
    return Path(__file__).resolve().parents[3]


def _collect_workspace_roots_with_mon_robot() -> list[Path]:
    """Ancestors (and ``DEXIA_WORKSPACE``) that contain ``src/mon_robot_description``."""
    roots: list[Path] = []
    seen: set[Path] = set()

    env = os.environ.get("DEXIA_WORKSPACE", "").strip()
    if env:
        p = Path(env).expanduser().resolve()
        if (p / "src" / "mon_robot_description").is_dir() and p not in seen:
            roots.append(p)
            seen.add(p)

    def walk_chain(start: Path) -> None:
        here = start.resolve()
        for _ in range(24):
            if (here / "src" / "mon_robot_description").is_dir() and here not in seen:
                roots.append(here)
                seen.add(here)
            if here.parent == here:
                break
            here = here.parent

    walk_chain(Path(__file__).resolve().parent)
    walk_chain(Path.cwd())
    return roots


def default_embedded_rviz_config() -> str:
    """RViz2 config next to `configs/dexia_viewport_only.rviz` (portable, no hardcoded home)."""
    p = interface_package_dir() / "configs" / "dexia_viewport_only.rviz"
    return str(p) if p.is_file() else ""


def find_colcon_workspace_root() -> Path | None:
    """
    Resolve the workspace that owns ``src/mon_robot_description``.

    When ``applications/interface-graphique`` is nested under a MoveIt colcon workspace (e.g.
    ``~/Desktop/ws_moveit``), prefer that **parent** if it has ``install/setup.bash``,
    so URDF matches the built workspace. Otherwise use the inner ``dexia_final`` clone.
    """
    roots = _collect_workspace_roots_with_mon_robot()
    if not roots:
        return None
    install_roots = [
        r
        for r in roots
        if (r / "install" / "setup.bash").is_file() or (r / "install" / "local_setup.bash").is_file()
    ]
    if install_roots:
        return min(install_roots, key=lambda p: len(p.parts))
    return max(roots, key=lambda p: len(p.parts))


def resolve_ros_workspace_root() -> Path | None:
    """
    Colcon workspace root (``install/setup.bash`` present), for launching ``ros2 launch`` stacks.

    Uses ``DEXIA_WORKSPACE`` if set, else walks upward from this file and from ``cwd``.
    If several trees have ``install/``, prefers the **outer** workspace (shorter path).
    """
    env = os.environ.get("DEXIA_WORKSPACE", "").strip()
    if env:
        p = Path(env).expanduser().resolve()
        if (p / "install" / "setup.bash").is_file() or (p / "install" / "local_setup.bash").is_file():
            return p

    found: list[Path] = []
    seen: set[Path] = set()
    for start in (Path(__file__).resolve().parent, Path.cwd()):
        p = start.resolve()
        for _ in range(24):
            if (
                (p / "install" / "setup.bash").is_file()
                or (p / "install" / "local_setup.bash").is_file()
            ) and p not in seen:
                found.append(p)
                seen.add(p)
            if p.parent == p:
                break
            p = p.parent
    if found:
        return min(found, key=lambda q: len(q.parts))
    return find_colcon_workspace_root()


def resolve_default_urdf_path() -> str:
    """
    Prefer DEXIA_URDF_PATH, then the modified panda.urdf (since the user is using it for MoveIt),
    then mon_robot_description mesh URDF, then configs/dexia_arm.urdf.
    """
    env = os.environ.get("DEXIA_URDF_PATH", "").strip()
    if env and Path(env).is_file():
        return env

    ws = find_colcon_workspace_root()
    if ws is not None:
        mon = ws / "src" / "mon_robot_description" / "urdf" / "robot.urdf"
        if mon.is_file():
            return str(mon)

    dexia = interface_package_dir() / "configs" / "dexia_arm.urdf"
    if dexia.is_file():
        return str(dexia)
    return ""


def prepend_install_prefixes_to_ament(env: dict[str, str]) -> None:
    """
    Prepend colcon ``install/<pkg>`` prefixes so RViz resolves ``package://`` like ``source install/setup.bash``.

    Inserts every direct child of ``install/`` that looks like an ament prefix (has ``share/``),
    not only ``mon_robot_description``, so plugins and message types stay consistent with a full workspace.
    """
    ws = find_colcon_workspace_root()
    if ws is None:
        return
    inst = ws / "install"
    if not inst.is_dir():
        return

    ap = env.get("AMENT_PREFIX_PATH", "").strip()
    parts = [p for p in ap.split(":") if p]
    seen = set(parts)

    extra: list[str] = []
    try:
        children = sorted(p for p in inst.iterdir() if p.is_dir())
    except OSError:
        children = []

    for c in children:
        if not (c / "share").is_dir():
            continue
        s = str(c.resolve())
        if s not in seen:
            extra.append(s)
            seen.add(s)

    # Preserve user's order after our prepends: newest-first among discovered install trees.
    env["AMENT_PREFIX_PATH"] = ":".join(extra + parts)
