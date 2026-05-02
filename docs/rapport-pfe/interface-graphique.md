# Interface graphique DeXia

## 1. Contexte et problématique

La commande d’un bras robotique à six degrés de liberté (6 DDL) et d’une pince en laboratoire ou en démonstration nécessite une **interface accessible** aux utilisateurs non spécialistes ROS : visualisation du modèle, réglage des articulations, séquences de mouvement et, le cas échéant, liaison avec la simulation ou le matériel réel. La problématique est de proposer une **application bureau unifiée** tout en restant compatible avec l’écosystème **ROS 2 Humble** et **MoveIt 2**.

## 2. Objectifs

- Fournir une **interface graphique** (IHM) locale, réactive, pour piloter et programmer le bras DeXia.
- Permettre le **mode autonome** (sans ROS) pour la démonstration cinématique et la préparation de séquences.
- Permettre le **mode connecté** : publication / abonnement aux topics ROS (`JointState`, trajectoires, description du robot) et intégration optionnelle avec **MoveItPy** pour la planification.
- Offrir une **programmation par blocs** (Blockly) et un **visualiseur 3D** (OpenGL) alignés sur le modèle URDF du robot.

## 3. Architecture technique

| Couche | Rôle | Technologies |
|--------|------|--------------|
| Présentation | Fenêtres, barres d’outils, thème, splash | **PySide6** (Qt6), QSS |
| Composants UI | Panneaux commande bras, blocs, viewer 3D | Widgets Qt, WebEngine (Blockly) |
| Contrôleur applicatif | Orchestration joints, ROS, série | `DexiaRobotController` (Python) |
| Services | Cinématique, URDF, trajectoires, XML de programme | Modules `robot/` |
| Données | URDF du bras, meshes, configs RViz | Fichiers `configs/`, résolution via `urdf_paths` |

Le code source principal se trouve sous :

`applications/interface-graphique/interface_dexia/dexia_robot_interface/`

La racine du dépôt « interface » est détectée dynamiquement (`dexia_repo_root`) pour charger logos et ressources sans chemin absolu figé.

## 4. Intégration avec le reste du projet

- **Modèle géométrique** : en priorité le `robot.urdf` du workspace parent (`src/mon_robot_description`) lorsque le workspace colcon est compilé et sourcé ; sinon URDF embarqué dans le clone.
- **Variable d’environnement** : `DEXIA_WORKSPACE` force la racine du workspace MoveIt pour cohérence avec **moveit_bridge** et RViz.
- **Lancement** : `bash features/interface-graphique/run.sh` depuis la racine du workspace MoveIt.

## 5. Mise en œuvre (points saillants pour le rapport)

- Séparation **UI / logique robot** : le panneau de commande émet des signaux ; le contrôleur applique limites articulaires lues depuis l’URDF.
- **Gestion des ports série** (Arduino) en option pour l’exécution sur banc réel.
- **Qualité perçue** : thème couleur (charte DeXia), icônes, gestion X11/Wayland pour l’affichage Linux.

## 6. Exploitation et prérequis

- Python 3.10+, dépendances listées dans `applications/interface-graphique/interface_dexia/requirements.txt` (PySide6, numpy, pyserial, PyOpenGL, etc.).
- ROS 2 Humble optionnel pour les fonctions avancées (topics, MoveIt).

## 7. Limites et perspectives

- L’interface ne remplace pas **move_group** : la planification globale pick & place reste assurée par les nœuds MTC côté ROS.
- Perspectives : tutoriel utilisateur intégré, internationalisation renforcée, tests automatisés UI.

## 8. Références dans le dépôt

- `applications/interface-graphique/interface_dexia/README.md`
- `features/interface-graphique/README.md` et `run.sh`
