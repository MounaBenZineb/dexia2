# Lancer l’interface DeXia avec le bras réel

Ce guide décrit comment faire tourner l’**application graphique DeXia** connectée au **matériel** (Arduino / servos, stack ROS 2 `moveit_bridge`).

**Prérequis**

- Ubuntu 22.04 (ou équivalent) avec **ROS 2 Humble** installé.
- Workspace colcon compilé : `~/Desktop/ws_moveit` (adapter le chemin si besoin).
- Dépendances Python de l’interface : voir `applications/interface-graphique/interface_dexia/requirements.txt`.
- Câble USB vers la carte Arduino : port série du type `/dev/ttyACM0` ou `/dev/ttyUSB0` (vérifier avec `ls /dev/ttyACM*` après branchement).
- Droits d’accès au port série : l’utilisateur doit être dans le groupe `dialout`, ou utiliser `sudo` pour le nœud qui ouvre le port (selon votre launch).

---

## Étape 1 — Stack ROS 2 + pont série (terminal 1)

Depuis la **racine du workspace** :

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
```

Lancer le stack **bras réel** (remplacer le port série si nécessaire ; défaut ``/dev/ttyACM0``).
Le paquet inclut **``dexia_live_command_bridge``** : les consignes ``/dexia/command/joints`` et
``/dexia/command/gripper`` (interface ou téléop main) sont converties en trajectoires vers l'Arduino.

```bash
ros2 launch moveit_bridge dexia_real_pickplace.launch.py \
  use_fake_hardware:=false \
  serial_port:=/dev/ttyACM0 \
  use_gui:=false \
  run_detector:=false \
  run_pick_place:=false
```

**Rôle de ce launch (résumé)** : MoveIt / `ros2_control`, topics d’articulations, et pont vers l’Arduino via `/joint_command` (lignes `MODE 0`, `SPD n`, `servo angle`, etc.).

Attendre que les nœuds soient stables avant d’ouvrir l’interface.

**Variante** (stack plus complète avec RViz intégré au besoin) :

```bash
ros2 launch moveit_bridge dexia_moveit_stack.launch.py
```

---

## Étape 2 — Interface DeXia (terminal 2)

**Important** : sourcer le **même** workspace ROS avant de lancer Python, sinon l’interface reste souvent en **SIM MODE** et ne parle pas au bras réel.

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
cd applications/interface-graphique/interface_dexia
python3 -m pip install -r requirements.txt   # une fois ou après mise à jour
python3 dexia_robot_interface/main.py
```

### Vérifications dans l’UI

- Le bandeau / statut doit indiquer une connexion ROS opérationnelle (ex. **ROS READY**), pas uniquement **SIM MODE**.
- Les mouvements manuels (sliders), le mode intelligent (texte / voix côté ROS), et les programmes Blockly utilisent la même chaîne de commande que lorsque ROS et `/joint_command` sont actifs.

Si l’URDF ou les packages ne sont pas trouvés, forcer la racine du workspace :

```bash
export DEXIA_WORKSPACE=$HOME/Desktop/ws_moveit
```

---

## Port série incorrect

Lister les périphériques :

```bash
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

Relancer l’étape 1 avec le bon `serial_port:=/dev/tty...`.

---

## Agent vocal Gemini (optionnel, 3ᵉ processus)

L’interface et la voix sont **deux processus séparés**. Avec le robot déjà lancé comme ci-dessus, éviter de **dupliquer** MoveIt / RViz : lancer la voix **sans** `--with-robot` si la stack est déjà ouverte par le terminal 1.

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export GEMINI_API_KEY=...   # ou fichier .gemini_api_key à la racine du workspace
python3 src/mtc_tutorial/scripts/voice_agent_node.py
```

Si vous utilisez `--with-robot`, ne lancez **pas** en parallèle un second `dexia_real_pickplace` complet (conflits de nœuds / topics).

---

## Gemini vision + pick-and-place MTC (bras réel)

Le launch `dexia_pick_and_place/gemini_pick_place_real.launch.py` enchaîne la stack **`moveit_bridge/dexia_real_pickplace`** (MoveIt, pont trajectoires, Arduino) **sans** `direct_pick_place_node`, puis démarre **`gemini_vision_node`** et **`pick_place_node`** avec la même URDF (`mon_robot_description/urdf/robot.urdf`) et le SRDF MoveIt **`moveit_bridge/config/dexia.srdf`** que `move_group` réel (groupes `dexia_arm`, effecteur SRDF `gripper`).

**Prérequis** : workspace compilé avec `moveit_bridge`, `dexia_pick_and_place`, `mtc_tutorial`, `mon_robot_description` accessibles après `source install/setup.bash` (racine `~/Desktop/ws_moveit` et/ou overlay `pick_and_place/install` selon votre installation).

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
# Si vous ne sourcez que l’overlay pick_and_place :
# cd ~/Desktop/ws_moveit/pick_and_place && source install/setup.bash

python3 -m pip install -U google-genai opencv-python pillow

export GEMINI_API_KEY=...   # ou GOOGLE_API_KEY, ou fichier .gemini_api_key à la racine du workspace
```

**Test sans écriture série** (`dry_run:=true`, à couper une fois le port vérifié) :

```bash
ros2 launch dexia_pick_and_place gemini_pick_place_real.launch.py \
  use_rviz:=true \
  dry_run:=true \
  serial_port:=/dev/ttyACM0
```

**Bras réel** (vérifier le port avec `ls -l /dev/ttyACM* /dev/ttyUSB*`) :

```bash
ros2 launch dexia_pick_and_place gemini_pick_place_real.launch.py \
  use_rviz:=true \
  dry_run:=false \
  serial_port:=/dev/ttyACM0 \
  velocity_scaling:=0.2 \
  lift_distance:=0.08
```

**Essai sans caméra / sans modèle** (déclenchement manuel du même catalogue que Gemini) :

```bash
ros2 topic pub --once /trigger_pick_place std_msgs/msg/String "{data: cube_red_1}"
```

Autres IDs possibles : `cylinder_green_2`, `sphere_blue_3`, `box_yellow_4`, `cone_magenta_5`.

**Important** : ne pas lancer en parallèle `ros2 launch dexia_pick_and_place gemini_pick_place.launch.py` (stack mock + second `move_group`). Une seule stack MoveIt à la fois. Zone dégagée et vitesses prudentes pour le premier essai sur matériel.

---

## Wayland et RViz dans l’interface

Si la 3D / RViz ne s’affiche pas correctement dans le panneau :

```bash
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py
```

---

## Variables d’environnement utiles (vitesses, topics)

Les défauts du contrôleur visent la stack DeXia réelle. En cas de robot ou de topics différents, voir la section **ROS 2** du fichier `applications/interface-graphique/interface_dexia/README.md` (`DEXIA_ARM_TRAJECTORY_*`, `DEXIA_JOINT_COMMAND_TOPIC`, `DEXIA_HW_DEFAULT_SPD`, etc.).

---

## Rebuild après modification des packages ROS

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
colcon build --packages-select moveit_bridge
source install/setup.bash
```

---

## Résumé ordre de démarrage

1. Terminal 1 : `source` + `ros2 launch moveit_bridge dexia_real_pickplace.launch.py` (bras réel, bon port série).
2. Terminal 2 : `source` + `python3 dexia_robot_interface/main.py`.
3. Confirmer **ROS READY** dans l’interface, puis piloter le bras.

Pour toute démo **sans** matériel, utiliser `use_fake_hardware:=true` dans le launch au lieu de `false`, et adapter la doc d’usage en conséquence.
