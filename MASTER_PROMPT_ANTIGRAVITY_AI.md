# ════════════════════════════════════════════════════════════════════════════
#  MASTER PROMPT — PICK & PLACE ROBOTIQUE COMPLET
#  Cible : Antigravity AI  |  Stack : ROS2 + MoveIt2 + MTC
#  Commande : ros2 launch mtc_tutorial pick_place_demo.launch.py
# ════════════════════════════════════════════════════════════════════════════

## 🎯 CONTEXTE SYSTÈME

Tu es un expert ROS2/MoveIt2 senior. Tu dois implémenter un système pick & place
complet et production-ready pour un bras robotique réel, en utilisant :

- **ROS2 Humble/Iron** (middleware de communication)
- **MoveIt2** (planification de mouvement)
- **MoveIt Task Constructor (MTC)** (orchestration des tâches)
- **OMPL** (algorithmes de planification dans C-space)
- **KDL/TRAC-IK** (solveur cinématique inverse)
- **FCL** (détection de collision)

La commande de lancement cible est :
```bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

---

## 📚 ANALYSE COMPLÈTE DOCUMENTATION MOVEIT2

### ━━ MODULE 1 : OMPL (Open Motion Planning Library)
```
Rôle     : Planification dans l'espace des configurations (C-space)
Trigger  : MTC l'utilise pour les mouvements libres (Connect stages)
Algos    : RRTConnect (défaut), PRM*, LBKPIECE, BiTRRT, EST
Config   : ompl_planning.yaml → planner_configs + group config
API MTC  : mtc::solvers::PipelinePlanner(node, "ompl")
Clés     :
  - goal_joint_tolerance       → précision articulaire (1e-5 rad)
  - goal_position_tolerance    → précision position (1e-4 m)
  - planning_attempts          → tentatives max (10)
  - planning_time              → temps max (5.0 s)
  - start_state_max_bounds_error → tolérance état initial
```

### ━━ MODULE 2 : IK (Inverse Kinematics)
```
Rôle     : Convertir une pose cartésienne → angles articulaires
Solveurs :
  - KDL    : numérique, rapide, instable aux singularités
  - TRAC-IK: robuste, meilleur taux de succès (RECOMMANDÉ)
  - BioIK  : optimisation multi-objectifs
Config   : kinematics.yaml
  arm:
    kinematics_solver: trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin
    kinematics_solver_timeout: 0.005
    kinematics_solver_attempts: 3
    kinematics_solver_search_resolution: 0.005
    position_only_ik: false
API MTC  : Appelé implicitement dans GenerateGraspPose, MoveTo(pose)
Direct   : robot_state->setFromIK(jmg, target_pose, "tool0", 0.005)
```

### ━━ MODULE 3 : TRAJECTORY COMPUTATION
```
3a. Trajectoire Cartésienne (computeCartesianPath)
    Solver MTC : mtc::solvers::CartesianPath
    Usage      : Approche, descente, saisie, retrait
    Params     :
      setStepSize(0.005)              → résolution [m]
      setMaxVelocityScalingFactor()   → vitesse [0-1]
      setMaxAccelerationScalingFactor()
      setJumpThreshold(0.0)           → 0=désactivé

3b. Planification dans C-space (OMPL)
    Solver MTC : mtc::solvers::PipelinePlanner
    Usage      : Mouvements libres (home→pick, pick→place)
    Params     :
      setPlannerId("RRTConnect")
      setNumPlanningAttempts(5)
      setPlanningTime(5.0)

3c. Interpolation joints (rapide, sans collision)
    Solver MTC : mtc::solvers::JointInterpolationPlanner
    Usage      : Ouverture/fermeture pince, mouvements simples

3d. Time Parameterization (TOTG)
    Appliqué automatiquement sur chaque trajectoire planifiée
    Algo : IterativeParabolicTimeParameterization (IPTP)
    Algo2: TimeOptimalTrajectoryGeneration (TOGT) — plus précis
    Résultat : profile vitesse/accélération trapézoïdal respectant les limites
```

### ━━ MODULE 4 : MTC (MoveIt Task Constructor) — ARCHITECTURE COMPLÈTE
```
HIÉRARCHIE :
  Task
  └── Container (SerialContainer / ParallelContainer / WrapperStage)
      ├── Stage Propagating (CurrentState, ModifyPlanningScene)
      ├── Stage Generating  (GenerateGraspPose, GeneratePlacePose)
      └── Stage Connecting  (Connect → OMPL)

STAGES UTILISÉS DANS CE PROJET :
  ┌─────────────────────────────────────────────────────┐
  │ 1. CurrentState          → état articulaire courant  │
  │ 2. MoveTo(OPEN)          → ouvrir la pince           │
  │ 3. Connect               → OMPL : home → pre-grasp   │
  │ 4. SerialContainer PICK  →                           │
  │    ├── ApproachObject    → CartesianPath -Z           │
  │    ├── GenerateGraspPose → IK sur toutes les poses   │
  │    ├── AllowCollision    → désactiver collision obj   │
  │    ├── CloseGripper      → fermer pince              │
  │    └── LiftObject        → CartesianPath +Z           │
  │ 5. Connect               → OMPL : pick → pre-place   │
  │ 6. SerialContainer PLACE →                           │
  │    ├── LowerObject       → CartesianPath -Z           │
  │    ├── GeneratePlacePose → IK sur pose de dépôt      │
  │    ├── OpenGripper       → ouvrir pince              │
  │    ├── ForbidCollision   → réactiver collision        │
  │    └── RetreatFromPlace  → CartesianPath +Z           │
  │ 7. MoveTo(HOME)          → retour position home       │
  └─────────────────────────────────────────────────────┘

FLUX DE DONNÉES MTC :
  InterfaceState → [Stage] → InterfaceState
  Chaque stage reçoit un état de planification (PlanningScene + RobotState)
  et produit une solution (SolutionBase) avec trajectoire et coût.

PROPRIÉTÉS MTC IMPORTANTES :
  stage->setProperty("eef", "gripper")       → end-effector
  stage->setProperty("group", "arm")         → groupe de planification
  stage->setProperty("ik_frame", ...)        → frame IK
  task->setProperty("object", "object")      → objet cible global
```

### ━━ MODULE 5 : PLANNING SCENE & COLLISION
```
PlanningSceneInterface :
  - applyCollisionObjects() → ajouter objets
  - applyAttachedCollisionObject() → attacher à EEF
  - removeCollisionObjects() → supprimer

FCL (Flexible Collision Library) :
  - OctoMap pour l'environnement 3D (si capteur 3D disponible)
  - BVH (Bounding Volume Hierarchy) pour les meshes

Dans MTC :
  auto allow = std::make_unique<mtc::stages::ModifyPlanningScene>("allow");
  allow->allowCollisions("object",
    task->getRobotModel()->getJointModelGroup("gripper")
      ->getLinkModelNamesWithCollisionGeometry(), true);
```

---

## 🏗️ STRUCTURE DU PACKAGE ROS2

```
mtc_tutorial/
├── CMakeLists.txt
├── package.xml
├── src/
│   └── pick_place_demo.cpp        ← NŒUD PRINCIPAL
├── launch/
│   └── pick_place_demo.launch.py  ← FICHIER DE LANCEMENT
├── config/
│   ├── ompl_planning.yaml         ← CONFIG OMPL
│   ├── kinematics.yaml            ← CONFIG IK
│   ├── joint_limits.yaml          ← LIMITES ARTICULAIRES
│   ├── moveit_controllers.yaml    ← CONTRÔLEURS
│   └── pick_place_params.yaml     ← PARAMÈTRES PICK&PLACE
└── rviz/
    └── pick_place.rviz            ← VISUALISATION
```

---

## 💻 IMPLÉMENTATION COMPLÈTE

### → Voir les fichiers joints :
- `src/pick_place_demo.cpp`     — Code C++ complet MTC
- `launch/pick_place_demo.launch.py` — Launch file complet
- `config/ompl_planning.yaml`   — Configuration OMPL
- `config/kinematics.yaml`      — Solveur IK
- `CMakeLists.txt`              — Build system
- `package.xml`                 — Dépendances ROS2

---

## 🔧 INSTRUCTIONS D'ADAPTATION

Avant de compiler, modifier ces valeurs selon ton URDF/SRDF :

| Paramètre            | Valeur par défaut | À changer si...                    |
|----------------------|-------------------|------------------------------------|
| ARM_GROUP            | "arm"             | ton groupe s'appelle différemment  |
| GRIPPER_GROUP        | "gripper"         | idem pour la pince                 |
| BASE_FRAME           | "base_link"       | ton frame racine est différent     |
| EEF_FRAME            | "tool0"           | ton EEF frame est différent        |
| GRIPPER_OPEN         | "open"            | nom de la pose dans le SRDF        |
| GRIPPER_CLOSED       | "close"           | nom de la pose fermée              |
| object pose (x,y,z)  | (0.3, 0.0, 0.05)  | position réelle de l'objet         |
| APPROACH_DISTANCE    | 0.10 m            | selon la géométrie de ta pince     |
| LIFT_DISTANCE        | 0.15 m            | selon la hauteur disponible        |

---

## 🚀 BUILD & RUN

```bash
# 1. Copier le package
cp -r mtc_tutorial ~/Desktop/ws_moveit/src/

# 2. Installer les dépendances
cd ~/Desktop/ws_moveit
rosdep install --from-paths src --ignore-src -r -y

# 3. Compiler
colcon build --packages-select mtc_tutorial --cmake-args -DCMAKE_BUILD_TYPE=Release

# 4. Sourcer
source install/setup.bash

# 5. Lancer (sans hardware — simulation Gazebo/fake)
ros2 launch mtc_tutorial pick_place_demo.launch.py

# 6. Lancer avec hardware réel
ros2 launch mtc_tutorial pick_place_demo.launch.py use_fake_hardware:=false
```
