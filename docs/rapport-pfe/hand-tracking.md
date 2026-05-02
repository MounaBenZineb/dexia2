# Suivi de la main et téléopération (Hand tracking)

## 1. Contexte et problématique

La téléopération naturelle du bras par **gestes et position de la main** permet une interaction intuitive, utile en recherche HRI (Human-Robot Interaction) et pour des démonstrations sans périphérique dédié. La problématique est d’**extraire** en temps réel la pose et les gestes depuis une **caméra RGB**, puis de les **mapper** sur des commandes articulaires ou des waypoints compatibles avec MoveIt / Servo, tout en garantissant la sécurité (pause, arrêt).

## 2. Objectifs

- Détecter la main et des **gestes** (ex. pouce haut/bas, paume ouverte, poing fermé) via **MediaPipe** (Tasks / Landmarker).
- Publier des messages ROS standardisés (`PoseStamped` pour waypoint, `String` pour le geste, flux `sensor_msgs/Image` annoté si besoin).
- Relier ces sorties à des nœuds de **pont** (`hand_bridge`, `hand_direct_joint`, etc.) pour commander le bras ou déclencher des comportements (pause, tracking).
- S’intégrer à une stack MoveIt Dexia (`dexia_hand_teleop_moveit_stack`) lorsque la simulation ou le matériel est disponible.

## 3. Architecture technique

| Composant | Rôle |
|-----------|------|
| `hand_teleop_node` | Capture caméra, inférence MediaPipe, publication waypoint / gestes |
| `hand_bridge_node` | Filtre / activation du suivi, logique de reprise |
| `hand_direct_joint_node` | Association gestes ↔ articulations / gripper |
| `hand_follower_node` | Suivi de consigne |
| Launches `robot_hri` | `arm_hand_teleop.launch.py`, `custom_arm_hand_teleop.launch.py`, etc. |

Dépendances typiques : **rclpy**, **cv_bridge**, **OpenCV**, **MediaPipe**, modèles `.task` dans le paquet.

## 4. Intégration avec le reste du projet

- Paquet ROS **`robot_hri`** (`src/robot_hri/`) : point central HRI (main, scène, voix selon les nœuds activés).
- Scripts shell : `scripts/hri/run_arm_hand_teleop.sh`, `run_teleop_external.sh` (résolution du workspace via `scripts/lib/colcon_root.sh`).
- **Lancement** : `bash features/hand-tracking/run.sh`.

## 5. Mise en œuvre (points pour le rapport)

- Chaîne **perception → décision → commande** explicitée dans le rapport (schéma de topics recommandé).
- Discussion sur la **latence** caméra / inférence et sur le **réglage d’exposition** pour la robustesse des gestes.
- Paramètres de launch : fenêtre externe, RViz, activation pick & place combinée, index caméra.

## 6. Exploitation

1. Compiler le paquet `robot_hri` (`colcon build --packages-select robot_hri`).
2. Sourcer l’environnement, brancher ou sélectionner la caméra (`/dev/video*`).
3. Lancer le fichier launch adapté au scénario (téléop seule ou combinée avec pick & place).

## 7. Limites et perspectives

- Sensibilité à l’éclairage et à l’arrière-plan ; calibration utilisateur.
- Perspectives : fusion avec la détection d’objets 3D, apprentissage de gestes personnalisés.

## 8. Références dans le dépôt

- `src/robot_hri/robot_hri/hand_teleop_node.py` et nœuds associés
- `src/robot_hri/launch/`
- `features/hand-tracking/README.md`
