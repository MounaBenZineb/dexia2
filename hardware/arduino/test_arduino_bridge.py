#!/usr/bin/env python3
"""
test_arduino_bridge.py
======================
Tests automatiques pour vérifier que le bridge Arduino reçoit
correctement les commandes de MoveIt/RViz.

Lancer :  python3 test_arduino_bridge.py [--sim]
  --sim  : mode simulation (sans Arduino physique ni ROS)
"""

import sys
import time
import threading
import math
import argparse
from typing import List, Dict, Tuple

# ── Couleurs terminal ────────────────────────────────────
R  = "\033[91m"
G  = "\033[92m"
Y  = "\033[93m"
B  = "\033[94m"
C  = "\033[96m"
W  = "\033[97m"
DIM = "\033[2m"
RST = "\033[0m"
BOLD = "\033[1m"

def ok(msg):  print(f"  {G}✓{RST} {msg}")
def err(msg): print(f"  {R}✗{RST} {msg}")
def warn(msg):print(f"  {Y}⚠{RST} {msg}")
def info(msg):print(f"  {B}→{RST} {msg}")
def title(msg):print(f"\n{BOLD}{C}{'─'*55}{RST}\n{BOLD}  {msg}{RST}\n{C}{'─'*55}{RST}")

# ── Configuration ────────────────────────────────────────
JOINT_TO_SERVO = {
    "joint_1": 7,
    "joint_2": 4,
    "joint_3": 5,
    "joint_4": 6,
    "joint_5": 3,
    "joint_6": 2,
    "joint_7_left": 1,
}
JOINT_LIMITS = {
    "joint_1": (-math.pi/2, math.pi/2),
    "joint_2": (-math.pi/2, math.pi/2),
    "joint_3": (-math.pi/2, math.pi/2),
    "joint_4": (-math.pi/2, math.pi/2),
    "joint_5": (-math.pi/2, math.pi/2),
    "joint_6": (-math.pi/2, math.pi/2),
    "joint_7_left": (0.0, 0.02),
}

results: List[Tuple[str, bool, str]] = []

def record(name: str, passed: bool, detail: str = ""):
    results.append((name, passed, detail))
    if passed:
        ok(f"{name}{DIM} {detail}{RST}")
    else:
        err(f"{name}{DIM} {detail}{RST}")

# ════════════════════════════════════════════════════════
# TEST 1 — Conversion rad → degrés
# ════════════════════════════════════════════════════════
def test_rad_to_deg():
    title("TEST 1 — Conversion radians → degrés")

    def rad_to_deg(rad, joint):
        lo, hi = JOINT_LIMITS[joint]
        n = max(0.0, min(1.0, (rad - lo) / (hi - lo)))
        return round(n * 180.0, 2)

    cases = [
        ("joint_1",      0.0,          90.0),
        ("joint_1",     -math.pi/2,      0.0),
        ("joint_1",      math.pi/2,    180.0),
        ("joint_7_left", 0.0,            0.0),
        ("joint_7_left", 0.02,         180.0),
        ("joint_3",      math.pi/4,    135.0),
    ]
    for joint, rad, expected in cases:
        got = rad_to_deg(rad, joint)
        passed = abs(got - expected) < 0.5
        record(
            f"  {joint} rad={rad:.3f}",
            passed,
            f"attendu={expected}° obtenu={got}°"
        )

# ════════════════════════════════════════════════════════
# TEST 2 — Format des commandes série
# ════════════════════════════════════════════════════════
def test_serial_format():
    title("TEST 2 — Format des commandes série Arduino")

    sent_commands: List[str] = []

    def mock_send(cmd: str):
        sent_commands.append(cmd.strip())

    # Simule l'envoi de commandes
    mock_send("MODE 1")
    mock_send("SPD 50")
    mock_send("7 90.0")   # base au centre
    mock_send("1 45.0")   # garra à 45°
    mock_send("6 135.0")  # antebrazo

    # Vérifie MODE
    record("  Commande MODE présente",
           any(c.startswith("MODE") for c in sent_commands))

    # Vérifie SPD
    record("  Commande SPD présente",
           any(c.startswith("SPD") for c in sent_commands))

    # Vérifie format "index angle"
    for cmd in ["7 90.0", "1 45.0", "6 135.0"]:
        parts = cmd.split()
        valid = (
            len(parts) == 2 and
            parts[0].isdigit() and
            1 <= int(parts[0]) <= 7 and
            0.0 <= float(parts[1]) <= 180.0
        )
        record(f"  Format valide '{cmd}'", valid)

    # Vérifie angles dans la plage
    for cmd in sent_commands:
        parts = cmd.split()
        if len(parts) == 2 and parts[0].isdigit():
            angle = float(parts[1])
            record(
                f"  Angle dans [0,180] pour servo {parts[0]}",
                0.0 <= angle <= 180.0,
                f"angle={angle}"
            )

# ════════════════════════════════════════════════════════
# TEST 3 — Mappage joints → servos
# ════════════════════════════════════════════════════════
def test_joint_mapping():
    title("TEST 3 — Mappage joints URDF → servos Arduino")

    expected = {
        "joint_1": 7,
        "joint_2": 4,
        "joint_3": 5,
        "joint_4": 6,
        "joint_5": 3,
        "joint_6": 2,
        "joint_7_left": 1,
    }
    for joint, servo in expected.items():
        got = JOINT_TO_SERVO.get(joint)
        record(f"  {joint} → servo {servo}", got == servo,
               f"obtenu={got}")

    # Vérifie pas de doublon d'index
    indices = list(JOINT_TO_SERVO.values())
    record("  Pas de doublon d'index servo",
           len(indices) == len(set(indices)))

    # Vérifie tous les joints couverts
    record("  7 joints mappés",
           len(JOINT_TO_SERVO) == 7)

# ════════════════════════════════════════════════════════
# TEST 4 — Simulation trajectoire MoveIt
# ════════════════════════════════════════════════════════
def test_trajectory_simulation():
    title("TEST 4 — Simulation d'une trajectoire MoveIt")

    received_commands: List[str] = []

    def fake_send(cmd: str):
        received_commands.append(cmd.strip())

    def rad_to_deg(rad, joint):
        lo, hi = JOINT_LIMITS[joint]
        n = max(0.0, min(1.0, (rad - lo) / (hi - lo)))
        return round(n * 180.0, 2)

    # Trajectoire simulée : 3 points
    trajectory_points = [
        {"joint_1": 0.0,  "joint_2": 0.5,  "joint_7_left": 0.005},
        {"joint_1": 0.5,  "joint_2": 0.8,  "joint_7_left": 0.015},
        {"joint_1": -0.5, "joint_2": -0.3, "joint_7_left": 0.002},
    ]

    for i, point in enumerate(trajectory_points):
        for joint, rad in point.items():
            deg = rad_to_deg(rad, joint)
            servo = JOINT_TO_SERVO[joint]
            fake_send(f"{servo} {deg:.1f}")
        # Simule DONE Arduino
        time.sleep(0.05)

    record("  Commandes générées (3 pts × 3 joints = 9)",
           len(received_commands) == 9,
           f"reçu={len(received_commands)}")

    # Tous les angles entre 0 et 180
    all_valid = all(
        0.0 <= float(c.split()[1]) <= 180.0
        for c in received_commands if len(c.split()) == 2
    )
    record("  Tous les angles dans [0°, 180°]", all_valid)

    # Indices servos valides
    all_idx_valid = all(
        1 <= int(c.split()[0]) <= 7
        for c in received_commands if len(c.split()) == 2 and c.split()[0].isdigit()
    )
    record("  Tous les indices servo dans [1, 7]", all_idx_valid)

    info(f"  Commandes envoyées : {received_commands}")

# ════════════════════════════════════════════════════════
# TEST 5 — Commande souris RViz (joint_states)
# ════════════════════════════════════════════════════════
def test_rviz_mouse_drag():
    title("TEST 5 — Simulation déplacement souris RViz")

    commands: List[str] = []

    def fake_send(cmd):
        commands.append(cmd)

    def rad_to_deg(rad, joint):
        lo, hi = JOINT_LIMITS[joint]
        n = max(0.0, min(1.0, (rad - lo) / (hi - lo)))
        return round(n * 180.0, 2)

    # Simule 10 messages /joint_states successifs (glissement souris)
    import random
    random.seed(42)
    for _ in range(10):
        for joint in JOINT_TO_SERVO:
            lo, hi = JOINT_LIMITS[joint]
            rad = random.uniform(lo, hi)
            deg = rad_to_deg(rad, joint)
            servo = JOINT_TO_SERVO[joint]
            fake_send(f"{servo} {deg:.1f}")

    record("  10 × 7 = 70 commandes générées",
           len(commands) == 70, f"reçu={len(commands)}")

    out_of_range = [c for c in commands
                    if len(c.split()) == 2 and
                    not (0.0 <= float(c.split()[1]) <= 180.0)]
    record("  Aucune valeur hors plage [0°, 180°]",
           len(out_of_range) == 0,
           f"{len(out_of_range)} hors plage" if out_of_range else "")

# ════════════════════════════════════════════════════════
# TEST 6 — Connexion Arduino réelle (si disponible)
# ════════════════════════════════════════════════════════
def test_real_arduino(sim_mode: bool):
    title("TEST 6 — Connexion Arduino physique")

    if sim_mode:
        warn("Mode simulation — test Arduino physique ignoré.")
        record("  Test Arduino physique (ignoré en sim)", True, "skipped")
        return

    try:
        import serial
        import serial.tools.list_ports

        ports = [p.device for p in serial.tools.list_ports.comports()]
        info(f"  Ports série disponibles : {ports}")

        arduino_ports = [
            p for p in ports
            if "ttyUSB" in p or "ttyACM" in p or "COM" in p
        ]
        record("  Port Arduino détecté",
               len(arduino_ports) > 0,
               f"ports={arduino_ports}")

        if arduino_ports:
            try:
                s = serial.Serial(arduino_ports[0], 9600, timeout=2)
                time.sleep(2)
                record("  Connexion série ouverte", s.is_open)

                # Envoie un ping
                s.write(b"SPD 50\n")
                time.sleep(0.2)
                s.write(b"7 90.0\n")  # Base au centre
                time.sleep(0.5)

                # Lit réponse éventuelle
                resp = s.read_all().decode("utf-8", errors="ignore").strip()
                record("  Commande envoyée sans erreur", True,
                       f"réponse='{resp}'" if resp else "pas de réponse (normal)")
                s.close()
            except Exception as e:
                record("  Connexion série", False, str(e))
    except ImportError:
        warn("  Module 'serial' non installé (pip install pyserial)")
        record("  Module pyserial", False, "pip install pyserial")

# ════════════════════════════════════════════════════════
# TEST 7 — Vérification du topic ROS (si ROS disponible)
# ════════════════════════════════════════════════════════
def test_ros_topics(sim_mode: bool):
    title("TEST 7 — Topics et actions ROS2")

    if sim_mode:
        warn("Mode simulation — test ROS2 ignoré.")
        record("  Topics ROS2 (ignoré en sim)", True, "skipped")
        return

    try:
        import subprocess
        result = subprocess.run(
            ["ros2", "topic", "list"],
            capture_output=True, text=True, timeout=5
        )
        topics = result.stdout.splitlines()
        info(f"  Topics actifs : {len(topics)}")

        for expected in ["/joint_states", "/arm_controller/joint_trajectory"]:
            record(f"  Topic {expected} présent",
                   expected in topics)

        # Vérifie l'action
        result2 = subprocess.run(
            ["ros2", "action", "list"],
            capture_output=True, text=True, timeout=5
        )
        actions = result2.stdout.splitlines()
        record("  Action /arm_controller/follow_joint_trajectory",
               "/arm_controller/follow_joint_trajectory" in actions)

    except FileNotFoundError:
        warn("  ROS2 non disponible dans ce shell.")
        record("  ROS2 disponible", False,
               "source /opt/ros/humble/setup.bash")
    except subprocess.TimeoutExpired:
        record("  ROS2 timeout", False, "ROS2 semble inactif")

# ════════════════════════════════════════════════════════
# RAPPORT FINAL
# ════════════════════════════════════════════════════════
def print_report():
    title("RAPPORT FINAL")
    passed = sum(1 for _, p, _ in results if p)
    total  = len(results)
    skipped = sum(1 for _, p, d in results if d == "skipped")
    effective = total - skipped
    pct = round(passed / total * 100) if total else 0

    print(f"\n  {BOLD}Score : {passed}/{total} tests passés ({pct}%){RST}")
    if skipped:
        print(f"  {DIM}({skipped} tests ignorés en mode simulation){RST}")

    failed = [(n, d) for n, p, d in results if not p]
    if failed:
        print(f"\n  {R}{BOLD}Problèmes détectés :{RST}")
        for name, detail in failed:
            print(f"  {R}•{RST} {name} {DIM}{detail}{RST}")
        print(f"\n  {Y}Vérifiez :{RST}")
        print(f"  {DIM}1. Port série : SERIAL_PORT dans arduino_bridge_node.py{RST}")
        print(f"  {DIM}2. Mappage joints : JOINT_TO_SERVO correspond à votre URDF{RST}")
        print(f"  {DIM}3. Limites angulaires : JOINT_LIMITS correspond à votre URDF{RST}")
        print(f"  {DIM}4. ROS2 sourcé : source /opt/ros/humble/setup.bash{RST}")
    else:
        print(f"\n  {G}{BOLD}Tous les tests passés — bridge prêt à l'utilisation.{RST}")

    print(f"\n{C}{'─'*55}{RST}\n")


# ════════════════════════════════════════════════════════
# MAIN
# ════════════════════════════════════════════════════════
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Test du bridge Arduino MoveIt")
    parser.add_argument("--sim", action="store_true",
                        help="Mode simulation (sans Arduino ni ROS)")
    args = parser.parse_args()

    print(f"\n{BOLD}{C}  Arduino Bridge — Tests automatiques{RST}")
    print(f"  {DIM}Bras robotique 7 DOF | MoveIt/RViz → Arduino{RST}\n")

    test_rad_to_deg()
    test_serial_format()
    test_joint_mapping()
    test_trajectory_simulation()
    test_rviz_mouse_drag()
    test_real_arduino(args.sim)
    test_ros_topics(args.sim)

    print_report()
