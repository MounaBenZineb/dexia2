#!/bin/bash
# ============================================================
#  🤖 DEXIA VOICE — Script de lancement tout-en-un
#  Usage : bash launch_dexia_voice.sh
#
#  Ce script :
#    1. Nettoie les anciens processus ROS
#    2. Ouvre RViz + MoveIt dans un nouveau terminal
#    3. Attend que move_group soit pret
#    4. Lance la scene + noeud MTC (mode ecoute topic)
#    5. Lance l'agent vocal Dexia ici
# ============================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../lib/colcon_root.sh
source "$SCRIPT_DIR/../lib/colcon_root.sh"
WS="$(_colcon_workspace_root "$SCRIPT_DIR")" || {
  echo "Erreur: workspace colcon introuvable."
  exit 1
}

# ── Couleurs console ────────────────────────────────────────
GRN='\033[0;32m'; YEL='\033[1;33m'; CYN='\033[0;36m'; RED='\033[0;31m'; NC='\033[0m'

echo -e "${CYN}"
echo "  ██████╗ ███████╗██╗  ██╗██╗ █████╗ "
echo "  ██╔══██╗██╔════╝╚██╗██╔╝██║██╔══██╗"
echo "  ██║  ██║█████╗   ╚███╔╝ ██║███████║"
echo "  ██║  ██║██╔══╝   ██╔██╗ ██║██╔══██║"
echo "  ██████╔╝███████╗██╔╝ ██╗██║██║  ██║"
echo "  ╚═════╝ ╚══════╝╚═╝  ╚═╝╚═╝╚═╝  ╚═╝"
echo -e "${NC}"
echo -e "${YEL}  🤖 Dexia Voice — Lancement complet${NC}"
echo "=============================================="

# ── STEP 1 : Nettoyage ─────────────────────────────────────
echo -e "\n${YEL}🧹 Nettoyage des anciens processus ROS...${NC}"
pkill -9 -f "ros2_control_node"    2>/dev/null || true
pkill -9 -f "move_group"           2>/dev/null || true
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "rviz2"                2>/dev/null || true
pkill -9 -f "controller_manager"   2>/dev/null || true
pkill -9 -f "scene_node"           2>/dev/null || true
pkill -9 -f "mtc_node"             2>/dev/null || true
pkill -9 -f "voice_agent_node"     2>/dev/null || true
sleep 2
echo -e "${GRN}✅ Nettoyage termine${NC}"

# ── STEP 2 : Source de l'environnement ─────────────────────
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export LIBGL_ALWAYS_SOFTWARE=1

# ── STEP 3 : Ouvrir RViz + MoveIt dans Terminal 1 ──────────
echo -e "\n${YEL}🚀 Lancement RViz + MoveIt (Terminal 1)...${NC}"
gnome-terminal --title="🤖 RViz + MoveIt" -- bash -c "
  source /opt/ros/humble/setup.bash
  source $WS/install/setup.bash
  export LIBGL_ALWAYS_SOFTWARE=1
  echo '🚀 Demarrage RViz + MoveIt...'
  ros2 launch moveit_resources_panda_moveit_config demo.launch.py
  exec bash
" &

# ── STEP 4 : Attendre move_group ───────────────────────────
echo -e "\n${YEL}⏳ Attente de move_group (max 60s)...${NC}"
READY=0
for i in $(seq 1 30); do
  if ros2 node list 2>/dev/null | grep -q "move_group"; then
    echo -e "${GRN}✅ move_group detecte ! (${i}s * 2)${NC}"
    READY=1
    break
  fi
  printf "   attente... %02d/30\r" "$i"
  sleep 2
done

if [ "$READY" -eq 0 ]; then
  echo -e "${RED}❌ move_group non detecte apres 60s. Verifie Terminal 1.${NC}"
  exit 1
fi

# Laisser les controllers se charger completement
echo -e "${YEL}⏳ Chargement des controllers (5s)...${NC}"
sleep 5

# ── STEP 5 : Lancer scene + MTC listener dans Terminal 2 ───
echo -e "\n${YEL}🎭 Lancement Scene + MTC listener (Terminal 2)...${NC}"
gnome-terminal --title="🎭 Scene + MTC Listener" -- bash -c "
  source /opt/ros/humble/setup.bash
  source $WS/install/setup.bash
  echo '🎭 Demarrage scene et MTC (mode ecoute /trigger_pick_place)...'
  ros2 launch mtc_tutorial pick_place_demo.launch.py command:=listen
  exec bash
" &

# Laisser la scene se charger
echo -e "${YEL}⏳ Chargement de la scene (6s)...${NC}"
sleep 6

# ── STEP 6 : Lancer l'agent vocal Dexia ────────────────────
echo ""
echo -e "${GRN}=============================================="
echo -e "  🎤 DEXIA EST PRETE — PARLEZ DANS LE MICRO"
echo -e "  Exemples de commandes vocales :"
echo -e "    \"Prends la boite rouge a gauche\""
echo -e "    \"Hez el sandouq la7mar a9rec\""
echo -e "    \"Take the blue box on the right\""
echo -e "  Ctrl+C pour quitter"
echo -e "==============================================${NC}"
echo ""

cd "$WS"
python3 "$WS/src/mtc_tutorial/scripts/voice_agent_node.py"
