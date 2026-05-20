"""Allow `python -m dexia_robot_interface` from `applications/interface-graphique/interface_dexia`."""

from __future__ import annotations

from .main import main

if __name__ == "__main__":
    raise SystemExit(main())
