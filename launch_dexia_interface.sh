#!/bin/bash
# ═══════════════════════════════════════════════════════════════════════════════
#  LANCEUR INTEGRÉ — Interface DeXia + Bras Robotique + MoveIt
#  ROS2 Humble | Workspace: ~/Desktop/ws_moveit
# ═══════════════════════════════════════════════════════════════════════════════

set -e

echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║           DEXIA ROBOTICS INTERFACE — LANCEUR COMPLET                 ║"
echo "╚══════════════════════════════════════════════════════════════════════╝"
echo ""

# ── Configuration ──
WORKSPACE="/home/bessma/Desktop/ws_moveit"
INTERFACE_DIR="$WORKSPACE/dexia_interface/interface_dexia"
USE_FAKE_HARDWARE="true"  # false pour hardware réel
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"

export ROS_DOMAIN_ID

# ── Sourcer ROS2 ──
echo "[1/5] Sourcing ROS2 Humble..."
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"

# ── Vérifier dépendances Python ──
echo "[2/5] Vérification des dépendances Python..."
python3 -c "import PySide6, PyOpenGL, numpy, serial" 2>/dev/null || {
    echo "⚠️  Dépendances Python manquantes. Installation..."
    python3 -m pip install PySide6>=6.6.0 PySide6-Addons>=6.6.0 numpy>=1.24.0 pyserial>=3.5 PyOpenGL>=3.1.6 PyOpenGL-accelerate>=3.1.6
}

# ── Lancer ROS2 MoveIt Bridge (Terminal 1) ──
echo "[3/5] Lancement du bridge MoveIt..."
echo "    → ros2 launch moveit_bridge dexia_moveit_stack.launch.py"

if [ "$USE_FAKE_HARDWARE" = "true" ]; then
    LAUNCH_ARGS="use_fake_hardware:=true"
else
    LAUNCH_ARGS="use_fake_hardware:=false"
fi

# Lancer en arrière-plan
cd "$WORKSPACE"
ros2 launch moveit_bridge dexia_moveit_stack.launch.py $LAUNCH_ARGS &
ROS_PID=$!

# Attendre que MoveIt démarre
echo "    → Attente démarrage MoveIt (10s)..."
sleep 10

# ── Lancer l'Interface DeXia ──
echo "[4/5] Lancement de l'interface DeXia..."
echo "    → Interface graphique PySide6 + OpenGL"
echo ""

cd "$INTERFACE_DIR"
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py &
DEXIA_PID=$!

# ── Info finale ──
echo ""
echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║                      ✓ SYSTÈME LANCÉ                                 ║"
echo "╠══════════════════════════════════════════════════════════════════════╣"
echo "║  Interface DeXia : PID $DEXIA_PID                                     ║"
echo "║  MoveIt Bridge   : PID $ROS_PID                                       ║"
echo "║                                                                      ║"
echo "║  Fermeture :                                                         ║"
echo "║    - Interface : Fermer la fenêtre graphique                         ║"
echo "║    - ROS2      : kill $ROS_PID  ou  Ctrl+C dans le terminal         ║"
echo "╚══════════════════════════════════════════════════════════════════════╝"
echo ""
echo "Appuyez sur Ctrl+C pour arrêter tous les processus..."

# Attendre la fin
trap "echo ''; echo 'Arrêt des processus...'; kill $DEXIA_PID $ROS_PID 2>/dev/null; exit 0" INT
wait
