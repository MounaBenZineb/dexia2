# ╔══════════════════════════════════════════════════════════════════════════╗
# ║  GUIDE COMPLET — PICK & PLACE ANTIGRAVITY AI                           ║
# ║  MoveIt2 + MTC  |  ros2 launch mtc_tutorial pick_place_demo.launch.py  ║
# ╚══════════════════════════════════════════════════════════════════════════╝

## Environnement local

Invite et chemins utilisés dans ce dépôt : **`mouna@mouna:~/Desktop/ws_moveit$`** (soit **`/home/mouna/Desktop/ws_moveit`**). Les commandes `source ~/Desktop/ws_moveit/install/setup.bash` supposent ce workspace sous le répertoire personnel de l’utilisateur **mouna**.

## Carte du dépôt (fonctionnalités)

Les fonctionnalités (**interface graphique**, **pick & place**, **hand tracking**, **voix Gemini**, **manette**) sont décrites et lancées depuis le dossier **`features/`** (README + scripts `run.sh`). Le code ROS reste dans **`src/`** pour **colcon**.

Voir : [features/README.md](features/README.md).

**Documentation type PFE** (une fiche par fonctionnalité) : [docs/rapport-pfe/](docs/rapport-pfe/README.md).

## 📐 ARCHITECTURE TECHNIQUE COMPLÈTE

```
┌─────────────────────────────────────────────────────────────────────┐
│                    PIPELINE MTC COMPLET                             │
│                                                                     │
│  ① CurrentState ──► ② OpenGripper ──► ③ Connect(OMPL)             │
│                                              │                      │
│                                    ┌─────────▼──────────┐          │
│                                    │   PICK CONTAINER   │          │
│                                    │  ┌─────────────┐   │          │
│                                    │  │  Approach   │ CartesianPath│
│                                    │  │  (MoveRel)  │   │          │
│                                    │  ├─────────────┤   │          │
│                                    │  │ GenerateIK  │ IK Solver    │
│                                    │  │ (GraspPose) │   │          │
│                                    │  ├─────────────┤   │          │
│                                    │  │ AllowColl.  │ PlanScene    │
│                                    │  ├─────────────┤   │          │
│                                    │  │CloseGripper │ JointInterp  │
│                                    │  ├─────────────┤   │          │
│                                    │  │AttachObject │ PlanScene    │
│                                    │  ├─────────────┤   │          │
│                                    │  │  LiftObject │ CartesianPath│
│                                    │  └─────────────┘   │          │
│                                    └─────────┬──────────┘          │
│                                              │                      │
│                              ④ Connect(OMPL) ◄─┘                   │
│                                              │                      │
│                                    ┌─────────▼──────────┐          │
│                                    │  PLACE CONTAINER   │          │
│                                    │  ┌─────────────┐   │          │
│                                    │  │  LowerObj   │ CartesianPath│
│                                    │  ├─────────────┤   │          │
│                                    │  │ GenerateIK  │ IK Solver    │
│                                    │  │ (PlacePose) │   │          │
│                                    │  ├─────────────┤   │          │
│                                    │  │ OpenGripper │ JointInterp  │
│                                    │  ├─────────────┤   │          │
│                                    │  │ForbidColl.  │ PlanScene    │
│                                    │  ├─────────────┤   │          │
│                                    │  │DetachObject │ PlanScene    │
│                                    │  ├─────────────┤   │          │
│                                    │  │   Retreat   │ CartesianPath│
│                                    │  └─────────────┘   │          │
│                                    └─────────┬──────────┘          │
│                                              │                      │
│                                    ⑤ ReturnHome(OMPL)              │
└─────────────────────────────────────────────────────────────────────┘
```

---

## 🔧 ADAPTATION À TON BRAS (ÉTAPES OBLIGATOIRES)

### Étape 1 : Identifier les noms dans ton SRDF

```bash
# Lister les groupes de planification :
cat ~/Desktop/ws_moveit/src/moveit_bridge/config/dexia.srdf | grep "group name"

# Lister les poses nommées :
cat ~/Desktop/ws_moveit/src/moveit_bridge/config/dexia.srdf | grep "state name"

# Exemple SRDF attendu :
# <group name="arm"> ... </group>
# <group name="gripper"> ... </group>
# <group_state name="home" group="arm"> ... </group_state>
# <group_state name="open" group="gripper"> ... </group_state>
# <group_state name="close" group="gripper"> ... </group_state>
```

### Étape 2 : Modifier pick_place_params.yaml

```yaml
arm_group:          "TON_GROUPE_BRAS"       # ex: "manipulator", "robot_arm"
gripper_group:      "TON_GROUPE_PINCE"      # ex: "end_effector", "hand"
arm_home_pose:      "TON_HOME"              # ex: "ready", "zero"
gripper_open_pose:  "TON_OPEN"             # ex: "gripper_open"
gripper_close_pose: "TON_CLOSED"           # ex: "gripper_close"
base_frame:         "TON_BASE_FRAME"       # ex: "world", "base"
eef_link:           "TON_EEF_FRAME"        # ex: "grasp_frame", "tool0"
```

### Étape 3 : Adapter les positions

```yaml
# Position de l'objet (mesurer dans ta scène réelle)
object_x: 0.30   # [m] depuis base_link
object_y: 0.00
object_z: 0.05   # hauteur au-dessus de la table

# Position de dépôt
place_x: 0.30
place_y: 0.25
place_z: 0.10
```

### Étape 4 : Vérifier kinematics.yaml

```bash
# Installer TRAC-IK (recommandé) :
sudo apt install ros-humble-trac-ik-kinematics-plugin

# OU utiliser KDL (défaut, moins robuste) :
# kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
```

---

## 🏗️ INSTALLATION

```bash
# 1. Copier le package dans ton workspace
cp -r mtc_tutorial ~/Desktop/ws_moveit/src/

# 2. Installer les dépendances système
cd ~/Desktop/ws_moveit
rosdep install --from-paths src --ignore-src -r -y

# 3. Installer MTC si manquant
sudo apt install ros-humble-moveit-task-constructor-core \
                 ros-humble-moveit-task-constructor-visualization \
                 ros-humble-trac-ik-kinematics-plugin

# 4. Compiler uniquement ce package
colcon build --packages-select mtc_tutorial \
             --cmake-args -DCMAKE_BUILD_TYPE=Release

# 5. Sourcer
source install/setup.bash

# 6. Lancer
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

---

## 🐛 DIAGNOSTIC & TROUBLESHOOTING

### Problème : "No IK solution found"
```bash
# Causes possibles :
# - L'objet est hors de l'espace de travail du bras
# - eef_link mal configuré
# - Solveur IK timeout trop court

# Solution : augmenter le timeout et les tentatives
ik_timeout: 0.01      # doubler
ik_attempts: 15       # tripler
# ET vérifier que l'objet est accessible via RViz
```

### Problème : "Planning failed" (OMPL)
```bash
# Causes possibles :
# - Collision avec la table ou l'environnement
# - planning_time insuffisant

# Solution :
planning_time: 15.0   # augmenter à 15s
planning_attempts: 10

# Vérifier dans RViz : Displays → MotionPlanning → Planning Scene
```

### Problème : "Cartesian path failed (X%)"
```bash
# La trajectoire cartésienne est obstruée
# Réduire step_size peut aider :
cartesian_step_size: 0.001  # plus fin

# Ou augmenter jump_threshold pour ignorer les petits sauts
jump_threshold: 0.5  # valeur non nulle = filtrage saut
```

### Problème : "Controller action failed"
```bash
# Vérifier que les contrôleurs sont actifs :
ros2 control list_controllers

# Résultat attendu :
# joint_state_broadcaster[active]
# arm_controller[active]
# gripper_action_controller[active]

# Si inactif :
ros2 control switch_controllers --activate arm_controller
```

### Problème : "Task init failed"
```bash
# Souvent : le robot_description n'est pas publié
# Vérifier :
ros2 topic echo /robot_description

# Si vide : vérifier le launch file et le path URDF
```

---

## 🔬 DEBUG AVANCÉ

```bash
# Activer les logs MTC détaillés
ros2 launch mtc_tutorial pick_place_demo.launch.py \
  --ros-args --log-level pick_place_node:=DEBUG

# Visualiser les solutions dans RViz
# → Displays → Add → moveit_task_constructor/TaskSolutionVisualization

# Inspecter la Planning Scene
ros2 service call /get_planning_scene moveit_msgs/srv/GetPlanningScene

# Vérifier les topics MTC
ros2 topic list | grep task
# /move_group/monitored_planning_scene
# /rviz/moveit/move_group/update_start_state

# Forcer la replanification
ros2 service call /pick_place_node/trigger std_srvs/srv/Trigger
```

---

## 📊 PARAMÈTRES OMPL — TABLEAU DE RÉFÉRENCE

| Algorithme   | Vitesse  | Qualité  | Usage recommandé          |
|--------------|----------|----------|---------------------------|
| RRTConnect   | ⚡⚡⚡     | ★★★      | Pick & Place (DÉFAUT)     |
| PRM*         | ⚡⚡       | ★★★★★    | Espace très contraint     |
| LBKPIECE     | ⚡⚡⚡     | ★★★★     | Hautes dimensions (6+ DoF)|
| BiTRRT       | ⚡⚡       | ★★★★     | Espaces complexes         |
| EST          | ⚡⚡⚡⚡    | ★★       | Tests rapides             |

---

## 💡 CONSEILS ANTIGRAVITY AI

1. **Toujours tester en simulation d'abord** (`use_fake_hardware:=true`)
2. **Visualiser dans RViz** avant d'exécuter sur le hardware réel
3. **Réduire velocity_scaling à 0.1** pour les premiers tests réels
4. **Ajouter des padding** aux objets de collision pour sécurité
5. **Monitorer la Planning Scene** pour vérifier les attachements
6. **Utiliser TRAC-IK** plutôt que KDL pour les bras à 6+ DoF
7. **Vérifier les limites articulaires** dans joint_limits.yaml
# dexia_complet
# dexia_comp
