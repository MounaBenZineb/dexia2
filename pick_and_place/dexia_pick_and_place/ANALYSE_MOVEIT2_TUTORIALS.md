# Analyse technique — MoveIt2 Tutorials vers Dexia

## 1) Cartographie globale (`moveit2_tutorials-main`)
- `doc/examples`: 40 sous-dossiers, 232 fichiers
- `doc/tutorials`: 6 sous-dossiers, 63 fichiers
- `doc/how_to_guides`: 15 sous-dossiers, 92 fichiers

### Exemples principaux
- Planification: `motion_planning_api`, `motion_planning_pipeline`, `move_group_interface`, `moveit_cpp`
- Scène/collision: `planning_scene`, `planning_scene_ros_api`, `collision_environments`, `visualizing_collisions`
- Cinématique/IK: `kinematics`, `kinematics_configuration`, `ikfast`
- Trajectoires: `time_parameterization`, `trajopt_planner`
- Pick & place: `pick_place`, `moveit_grasps`, `moveit_deep_grasps`
- OMPL: `ompl_interface` (+ contraintes OMPL dans `how_to_guides/using_ompl_constrained_planning`)

### Tutoriels structurants
- `pick_and_place_with_moveit_task_constructor` (MTC): architecture de référence
- `quickstart_in_rviz`, `planning_around_objects`, `your_first_project`

## 2) Fichiers-clés ciblés (OMPL / IK / Trajectory / Pick&Place / MTC)

### OMPL
- `doc/examples/ompl_interface/ompl_interface_tutorial.rst`
- `doc/how_to_guides/using_ompl_constrained_planning/ompl_constrained_planning.rst`
- `doc/how_to_guides/using_ompl_constrained_planning/src/ompl_constrained_planning_tutorial.cpp`

### IK
- `doc/examples/kinematics/src/ros_api_tutorial.cpp`
- `doc/examples/ikfast/ikfast_tutorial.rst`
- `doc/examples/kinematics_configuration/kinematics_configuration_tutorial.rst`

### Trajectory
- `doc/concepts/trajectory_processing.rst`
- `doc/examples/time_parameterization/time_parameterization_tutorial.rst`
- `doc/how_to_guides/trajectory_cache/*`

### Pick and Place / MTC
- `doc/examples/pick_place/src/pick_place_tutorial.cpp`
- `doc/tutorials/pick_and_place_with_moveit_task_constructor/src/mtc_node.cpp`
- `doc/tutorials/pick_and_place_with_moveit_task_constructor/src/minimal.cpp`
- `doc/tutorials/pick_and_place_with_moveit_task_constructor/launch/*.launch.py`

## 3) Analyse modèle Dexia (URDF + MoveIt config)

### URDF Dexia source
- `src/mon_robot_description/urdf/robot.urdf`
- Base + 6 joints rotatifs: `joint_1 ... joint_6`
- Gripper prismatic: `joint_7_left`, `joint_7_right` (mimic)
- TCP: `grasp_frame` (joint fixe `grasp_frame_joint`)

### SRDF / Groupes MoveIt
- `src/moveit_bridge/config/custom_arm.srdf`
- Groupe bras: `arm` (chain `base_link -> grasp_frame`)
- Groupe pince: `gripper`
- Poses nommées: `home`, `open`, `close`
- End effector: `gripper` attaché à `grasp_frame`

### Config planification
- `src/moveit_bridge/config/kinematics.yaml` (KDL plugin)
- `src/moveit_bridge/config/ompl_planning.yaml` (planners OMPL dont RRTConnect)
- `src/moveit_bridge/config/joint_limits.yaml`
- `src/moveit_bridge/config/ros2_controllers.yaml`
- `src/moveit_bridge/config/gripper_moveit_controllers.yaml`

## 4) Mapping Panda (tutorial) -> Dexia
- `panda_arm` -> `arm`
- `hand` -> `gripper`
- `panda_hand` -> `grasp_frame`
- `panda_link0` -> `base_link`
- `ready` -> `home`

## 5) Nouveau package créé
Le package `dexia_pick_and_place` reprend l’architecture du tutoriel MTC:
- `CMakeLists.txt`
- `package.xml`
- `launch/mtc_demo.launch.py`
- `launch/mtc_demo_minimal.launch.py`
- `launch/pick_place_demo.launch.py`
- `launch/mtc.rviz`
- `src/mtc_node.cpp`
- `src/minimal.cpp`

Adaptations Dexia appliquées:
- Groupes, frames, poses nommées alignées SRDF Dexia
- Lancement MoveIt basé sur `moveit_bridge`
- Chargement controllers Dexia (`arm_controller`, `gripper_controller`)
- Paramètres pick/place exposés dans le launch

