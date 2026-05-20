# Interface graphique DeXia (rapport PFE)

## 1. Contexte et problematique

La commande d'un bras robotique a 6 degres de liberte (6 DDL) en contexte pedagogique et pre-industriel exige une IHM simple, visuelle et fiable. Les utilisateurs doivent pouvoir :

- manipuler les articulations manuellement,
- construire des sequences de mouvements,
- visualiser l'etat du robot,
- et, si necessaire, connecter l'application a ROS 2 / MoveIt 2 ou a une carte Arduino.

Le besoin principal est donc une **application bureau unifiee** qui fonctionne en mode autonome (sans stack ROS lance) et en mode connecte (topics, trajectoires, RViz, MoveIt).

## 2. Objectifs de la fonctionnalite

- Fournir une interface graphique locale pour piloter le bras DeXia de maniere intuitive.
- Integrer plusieurs modes de commande : manuel, programmation, execution de sequences.
- Autoriser une utilisation sans ROS pour la demonstration hors-ligne.
- Assurer la compatibilite avec ROS 2 Humble et MoveIt 2 pour les tests avances.
- Faciliter l'integration materielle via la liaison serie (Arduino) selon le besoin.

## 3. Architecture technique

### 3.1 Stack logicielle

| Couche | Role | Technologies |
|--------|------|--------------|
| Presentation | Fenetre principale, panneaux, style visuel | PySide6 (Qt6), QSS |
| Interaction | Widgets de commande, pages mode manuel/programme | Qt Widgets |
| Programmation | Interface de blocs | WebEngine + Blockly |
| Visualisation | Affichage modele robot / scene | OpenGL / composant 3D |
| Controle robot | Orchestration joints, trajectoires, mode serie/ROS | Python (`DexiaRobotController`) |
| Donnees | URDF, configurations, ressources images | `configs/`, `image/`, modules utilitaires |

### 3.2 Organisation dans le depot

- Application : `applications/interface-graphique/interface_dexia/`
- Point d'entree : `applications/interface-graphique/interface_dexia/dexia_robot_interface/main.py`
- Lanceur recommande : `features/interface-graphique/run.sh`

## 4. Fonctionnalites principales de l'interface

- Commande articulaire du bras (positions/cibles).
- Panneau de programmation de sequences.
- Mode intelligent avec retours visuels de l'assistant.
- Visualisation 3D du robot et de l'etat courant.
- Connexion ROS optionnelle (topics, bridge, MoveIt selon dispo).
- Connexion serie optionnelle vers electronique de commande.

## 5. Integration ROS / MoveIt dans le projet DeXia

- L'interface peut fonctionner seule, mais elle s'integre au workspace `ws_moveit`.
- Le script `run.sh` prepare l'environnement d'execution (source ROS si present, variables d'affichage Linux, `DEXIA_WORKSPACE`).
- En mode connecte, l'interface peut etre utilisee avec `moveit_bridge` pour synchroniser etats/commandes entre UI et stack robot.

## 6. Prerequis d'execution

- Ubuntu/Linux avec Python 3.10+.
- Dependances Python de `requirements.txt`.
- ROS 2 Humble (optionnel mais recommande pour l'integration robotique).
- Workspace compile si utilisation ROS : `~/Desktop/ws_moveit/install/setup.bash`.

## 7. Commandes pour lancer l'interface graphique

### 7.1 Methode recommandee (simple)

```bash
cd ~/Desktop/ws_moveit
bash features/interface-graphique/run.sh
```

Cette commande est la plus robuste pour ton contexte PFE : elle applique les variables utiles et lance directement l'interface.

### 7.2 Methode manuelle (developpement)

```bash
cd ~/Desktop/ws_moveit/applications/interface-graphique/interface_dexia
python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt
python3 dexia_robot_interface/main.py
```

### 7.3 Avec environnement ROS source

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
bash features/interface-graphique/run.sh
```

### 7.4 Option affichage Linux (si probleme Wayland/RViz)

```bash
cd ~/Desktop/ws_moveit/applications/interface-graphique/interface_dexia
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py
```

## 8. Commandes utiles pendant les essais

### 8.1 Verifier les noeuds ROS (si mode connecte)

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 node list
```

### 8.2 Lancer le bridge MoveIt (option integration complete)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch moveit_bridge moveit_bridge.launch.py
```

## 9. Protocole de demonstration (pour le rapport)

1. Lancer l'interface avec `bash features/interface-graphique/run.sh`.
2. Montrer le panneau de commande manuelle et la mise a jour des articulations.
3. Charger ou creer une sequence simple (programmation).
4. (Option ROS) afficher les noeuds actifs et la communication avec le bridge.
5. Conclure sur la complementarite : interface graphique (pilotage utilisateur) + stack MoveIt/MTC (planification).

## 10. Limites et perspectives

- L'interface ne remplace pas `move_group` pour la planification globale pick and place.
- Les performances visuelles peuvent dependre du backend graphique (X11/Wayland).
- Perspectives : guide utilisateur integre, tests UI automatises, profils de robot multi-configurations.

## 11. References dans le depot

- `features/interface-graphique/README.md`
- `features/interface-graphique/run.sh`
- `applications/interface-graphique/interface_dexia/README.md`
- `applications/interface-graphique/interface_dexia/dexia_robot_interface/main.py`
