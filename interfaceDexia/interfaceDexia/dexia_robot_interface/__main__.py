"""Allow `python -m dexia_robot_interface` from the `interfaceDexia/interfaceDexia` directory."""

from __future__ import annotations

from .main import main

if __name__ == "__main__":
    raise SystemExit(main())
