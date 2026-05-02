# 🤖 Guide de Lancement — MoveIt2 Pick & Place avec MTC
# Workspace : ~/Desktop/ws_moveit | ROS 2 Humble
#
# Environnement local (Mouna) : invite type `mouna@mouna:~/Desktop/ws_moveit$`
# → `~` = `/home/mouna` ; tous les `source …/install/setup.bash` pointent donc vers ce dossier.

---

## ✅ CHECKLIST AVANT DE COMMENCER

- [ ] L'ordinateur est allumé et connecté
- [ ] Un écran est disponible (RViz a besoin d'un display)
- [ ] Ouvrir **2 terminaux** (ex: deux onglets dans le terminal)

---

## 🚀 ÉTAPE 1 — TERMINAL 1 : Lancer l'environnement (RViz + MoveIt)

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 launch moveit_task_constructor_demo demo.launch.py
```

**Ce qui démarre :**
- 🪟 **RViz2** avec le bras Panda et le panneau Motion Planning Tasks
- 🧠 **move_group** — le cerveau de MoveIt (planification)
- 🤖 **ros2_control_node** — simulation des contrôleurs
- 📡 **robot_state_publisher** + **static_transform_publisher**
- ⚙️  **3 contrôleurs** : panda_arm_controller, panda_hand_controller, joint_state_broadcaster

⏳ **Attendre** que RViz soit complètement chargé (le bras Panda orange apparaît)

---

## 🦾 ÉTAPE 2 — TERMINAL 2 : Lancer le Pick & Place

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

**Ce qui se passe :**
1. Le robot model 'panda' se charge
2. OMPL (RRTConnect) cherche des solutions pour chaque stage
3. Les solutions apparaissent dans RViz → panneau **Motion Planning Tasks**
4. Le bras s'exécute automatiquement

⏳ **La planification peut prendre 1 à 3 minutes** — c'est normal !

---

## 👁️ ÉTAPE 3 — Visualiser et Contrôler dans RViz

### Panneau "Motion Planning Tasks" (haut gauche de RViz)

```
Motion Planning Tasks
└── demo task         [5✓  0✗  1.35s]
    ├── current                      ← état initial du robot
    ├── open hand                    ← ouvre le gripper
    ├── move to pick                 ← connexion vers l'objet
    ├── pick object                  ← container pick
    │   ├── approach object           ← approche en ligne droite
    │   ├── grasp pose IK             ← calcul poses de préhension
    │   ├── allow collision (hand,object)
    │   ├── close hand                ← ferme le gripper
    │   ├── attach object             ← attache le cylindre
    │   └── lift object               ← monte verticalement
    ├── move to place                ← connexion vers zone dépôt
    ├── place object                 ← container place
    │   ├── place pose IK             ← calcul pose de dépôt
    │   ├── open hand                 ← relâche l'objet
    │   ├── forbid collision          ← réactive collisions
    │   ├── detach object             ← détache le cylindre
    │   └── retreat                   ← recule en -X
    └── return home                  ← retour position "ready"
```

### 🖱️ Exécution Manuelle d'une Solution

1. **Cliquez** sur `demo task` (ou n'importe quel stage)
2. Une liste de solutions apparaît à droite avec un **coût** (ex: 0.0350)
3. **Cliquez sur un coût** → l'animation de la trajectoire s'affiche
4. Cliquez **`Exec`** (bouton en haut à droite du panneau) → le bras bouge !

---

## 🔧 COMMANDES UTILES

### Rebuilder après modification du code
```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
colcon build --mixin release --packages-select mtc_tutorial
source install/setup.bash
```

### Lancer uniquement les demos MTC (sans votre nœud)
```bash
# Demo cartésienne simple
ros2 launch moveit_task_constructor_demo run.launch.py exe:=cartesian

# Demo modulaire
ros2 launch moveit_task_constructor_demo run.launch.py exe:=modular

# Demo pick & place complète (version officielle)
ros2 launch moveit_task_constructor_demo run.launch.py exe:=pick_place_demo
```

### Vérifier que les packages sont disponibles
```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 pkg list | grep -E "moveit_task_constructor|mtc_tutorial"
```

---

## 📁 STRUCTURE DU PROJET

```
~/Desktop/ws_moveit/
├── features/                       ← une entrée par fonctionnalité (doc + run.sh)
│   ├── interface-graphique/
│   ├── pick-and-place/
│   ├── hand-tracking/
│   ├── gemini-voice/
│   └── manette-gamepad/            ← firmware (ex-hardware/gamepad)
├── applications/
│   └── interface-graphique/        ← appli PySide6 (clone dexia_final)
├── src/                            ← Paquets ROS 2 (colcon)
│   ├── mtc_tutorial/               ← pick & place MTC
│   ├── dexia_pick_and_place/
│   ├── moveit_bridge/              ← pont MoveIt / contrôleurs
│   ├── mon_robot_description/      ← URDF bras
│   ├── robot_hri/                  ← main, voix, scène
│   └── …                           ← panda, fanuc, FrankaTeleop, etc.
├── scripts/                        ← ros / hri / dexia
├── docs/
├── hardware/                       ← arduino, meshes-3d
├── tools/
├── config/
├── build/
└── install/
```

**Terminal 1 / 2 (exemple MTC)** : `bash scripts/ros/launch_demo.sh` puis `bash scripts/ros/launch_pick_place.sh` (ou `bash features/pick-and-place/run.sh` après le premier terminal).

---

## ⚠️ PROBLÈMES FRÉQUENTS

### RViz s'ouvre mais le bras n'apparaît pas
→ Attendez 10-15 secondes que tous les noeuds démarrent

### "Task planning failed" dans le terminal
→ Le planificateur n'a pas trouvé de solution. Relancez le nœud :
```bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

### Erreur "package not found"
→ Vous avez oublié de sourcer :
```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
```

### La planification est très lente
→ Normal ! OMPL (RRTConnect) explore l'espace de configuration.
Attendez 1 à 3 minutes.

### Le nœud Terminal 2 plante si Terminal 1 n'est pas lancé
→ Toujours lancer Terminal 1 en PREMIER et attendre que RViz soit chargé.

---

## 📊 INFOS TECHNIQUES

| Info | Valeur |
|------|--------|
| ROS Distro | Humble |
| Planificateur | OMPL (RRTConnect) |
| Simulation | Fake Hardware (ros2_control) |
| Robot | Panda (7 DOF + gripper) |
| Objet | Cylindre (h=10cm, r=2cm) |
| Position objet | x=0.5m, y=-0.25m |
| Position dépôt | y=+0.5m (frame objet) |

---

*Créé le 2026-03-06 | Projet MoveIt Task Constructor Tutorial*
