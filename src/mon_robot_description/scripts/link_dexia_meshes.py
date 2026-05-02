#!/usr/bin/env python3
"""Symlink STL files from workspace mesh sources into ``meshes/`` for URDF package:// paths."""

from __future__ import annotations

import os
import sys
from pathlib import Path

# URDF mesh basename -> source filename under ``<ws>/hardware/meshes-3d/`` (ou ``3D Model/``)
URDF_TO_SOURCE: dict[str, str] = {
    "Fixed_base.stl": "Fixed base.stl",
    "Support_Leg_1.stl": "Support Leg_1.stl",
    "Support_Leg_2.stl": "Support Leg_2.stl",
    "Support_Leg_3.stl": "Support Leg_3.stl",
    "Support_Leg_4.stl": "Support Leg_4.stl",
    "Support_Leg_5.stl": "Support Leg_5.stl",
    "Rotating_base.stl": "Rotating base.stl",
    "Rotating_base_adapter_for_servo1.stl": "Rotating base adapter for servo1.stl",
    "Rotating_base_adapter_for_servo2.stl": "Rotating base adapter for servo2.stl",
    "Rotating_base_central_cover.stl": "Rotating base central cover.stl",
    "Forearm_part_for_shaft.stl": "Forearm part for shaft.stl",
    "Forearm_for_servo.stl": "Forearm for servo.stl",
    "Forearm_rotation_joint_1.stl": "Forearm rotation joint_1.stl",
    "Forearm_rotation_joint_2.stl": "Forearm rotation joint_2.stl",
    "Forearm_Arm_joint_1.stl": "Forearm–Arm joint_1.stl",
    "Forearm_Arm_joint_2.stl": "Forearm–Arm joint_2.stl",
    "Forearm_Arm_joint_3.stl": "Forearm–Arm joint_3.stl",
    "Forearm_Arm_joint_4.stl": "Forearm–Arm joint_4.stl",
    "Forearm_Arm_joint_5.stl": "Forearm–Arm joint_5.stl",
    "Arm_part_for_servos.stl": "Arm part for servos.stl",
    "Arm_part_for_shafts.stl": "Arm part for shafts.stl",
    "Servo_mount_for_gripper_rotation.stl": "Servo mount for gripper rotation.stl",
    "Gripper_joint__servo_.stl": "Gripper joint (servo).stl",
    "Gripper_joint__shaft_.stl": "Gripper joint (shaft).stl",
    "Gripper_cover.stl": "Gripper cover.stl",
    "Gripper_servo_housing__rotary_part_.stl": "Gripper servo housing (rotary part).stl",
    "Gripper_joint_connector.stl": "Gripper joint connector.stl",
    "Gripper_rack_and_shaft_housing.stl": "Gripper rack and shaft housing.stl",
    "Gripper_shaft_support.stl": "Gripper shaft support.stl",
    "Rotary_Body_of_the_Gripper.stl": "Rotary Body of the Gripper.stl",
    "Rack_gear_housing.stl": "Rack gear housing.stl",
    "Gripper_gear.stl": "Gripper gear.stl",
    "Gripper_finger_1.stl": "Gripper finger_1.stl",
    "Rack_gear_1.stl": "Rack gear_1.stl",
    "Gripper_finger_2.stl": "Gripper finger_2.stl",
    "Rack_gear_2.stl": "Rack gear_2.stl",
}


def _mesh_source_dir(ws: Path) -> Path | None:
    """STL sources: prefer ``hardware/meshes-3d/3D Model/`` when present."""
    nested = ws / "hardware" / "meshes-3d" / "3D Model"
    if nested.is_dir():
        return nested
    for rel in ("hardware/meshes-3d", "3D Model"):
        d = ws / rel
        if d.is_dir():
            return d
    return None


def _resolve_paths() -> tuple[Path, Path | None, Path]:
    pkg = Path(__file__).resolve().parent.parent
    meshes = pkg / "meshes"
    ws = pkg.parent.parent
    three_d = _mesh_source_dir(ws)
    return meshes, three_d, ws


def main() -> int:
    meshes_dir, three_d, ws = _resolve_paths()
    if three_d is None:
        print(
            "link_dexia_meshes: skip (no hardware/meshes-3d nor 3D Model under workspace)",
            file=sys.stderr,
        )
        return 0

    meshes_dir.mkdir(parents=True, exist_ok=True)

    stale = set(URDF_TO_SOURCE) | set(URDF_TO_SOURCE.values())
    for p in list(meshes_dir.iterdir()):
        if p.name in stale:
            try:
                p.unlink()
            except OSError:
                pass

    ok = 0
    missing_src: list[str] = []

    for urdf_name, src_name in URDF_TO_SOURCE.items():
        src = three_d / src_name
        if not src.is_file():
            missing_src.append(str(src))
            continue
        dst = meshes_dir / urdf_name
        if dst.is_symlink() or dst.is_file():
            try:
                if dst.is_symlink() and dst.resolve() == src.resolve():
                    ok += 1
                    continue
                dst.unlink()
            except OSError:
                missing_src.append(f"cannot replace {dst}")
                continue
        try:
            os.symlink(src.resolve(), dst, target_is_directory=False)
            ok += 1
        except OSError as exc:
            print(f"link_dexia_meshes: symlink failed {dst} -> {src}: {exc}", file=sys.stderr)
            return 1

    if missing_src:
        for line in missing_src[:12]:
            print(f"link_dexia_meshes: missing {line}", file=sys.stderr)
        if len(missing_src) > 12:
            print(f"link_dexia_meshes: ... and {len(missing_src) - 12} more", file=sys.stderr)
        print("link_dexia_meshes: incomplete (build continues)", file=sys.stderr)
        return 0

    print(f"link_dexia_meshes: {ok} symlinks in {meshes_dir} (ws={ws})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
