#!/bin/bash
# ═══════════════════════════════════════════════════════════════════════════════
#  LANCEUR INTERFACE DEXIA — Avec bras robotique visible
# ═══════════════════════════════════════════════════════════════════════════════

set -e

WORKSPACE="/home/bessma/Desktop/ws_moveit"
INTERFACE_DIR="$WORKSPACE/dexia_interface/interface_dexia"

# Définir le workspace pour que l'interface trouve le modèle
export DEXIA_WORKSPACE="$WORKSPACE"

# Optionnel: forcer un URDF spécifique (décommenter si nécessaire)
# export DEXIA_URDF_PATH="$WORKSPACE/src/mon_robot_description/urdf/robot.urdf"

echo "╔══════════════════════════════════════════════════════════════════════╗"
echo "║         DEXIA INTERFACE — LANCEMENT AVEC ROBOT                       ║"
echo "╠══════════════════════════════════════════════════════════════════════╣"
echo "║ DEXIA_WORKSPACE: $DEXIA_WORKSPACE"
echo "╚══════════════════════════════════════════════════════════════════════╝"
echo ""

cd "$INTERFACE_DIR"

# Forcer X11 si nécessaire
if [ -n "$DISPLAY" ]; then
    echo "Lancement avec X11..."
    DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py
else
    echo "Lancement standard..."
    python3 dexia_robot_interface/main.py
fi
