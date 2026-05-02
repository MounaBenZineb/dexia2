# Pick and place automatisé (MoveIt Task Constructor)

## 1. Contexte et problématique

La tâche **pick and place** (saisir un objet dans l’espace de travail et le déposer à une autre pose) est au cœur de la robotique manipulateur industrielle et de service. Sous **ROS 2**, la planification multi-étapes (approche, préhension, retrait, transport, dépôt) peut être décrite de façon modulaire grâce au **MoveIt Task Constructor (MTC)**. La problématique du projet est d’**orchestrer** ces étapes pour un bras DeXia (ou en démonstration sur modèle type Panda) tout en visualisant les solutions dans **RViz2**.

## 2. Objectifs

- Décomposer la tâche en **stages** réutilisables (état courant, ouverture pince, connexions OMPL, conteneurs pick/place, retour à la pose d’attente).
- Utiliser des planificateurs **OMPL** (ex. RRTConnect) et des mouvements **cartésiens** pour les phases d’approche / retrait.
- Exposer des **paramètres ROS** (poses d’objet, groupes SRDF, frames effecteur) pour adapter le scénario au robot réel.
- Proposer une variante **Dexia** (`dexia_pick_and_place`) alignée sur les groupes `dexia_arm` / `dexia_gripper`.

## 3. Architecture technique

| Élément | Rôle |
|---------|------|
| `move_group` | Nœud MoveIt : scène, planification, exécution |
| Paquet `mtc_tutorial` | Exécutables C++17 : `pick_place_node`, `mtc_node` ; launches `pick_place_demo.launch.py` |
| Paquet `dexia_pick_and_place` | Variante MTC pour le bras Dexia (`mtc_demo.launch.py`, etc.) |
| `moveit_bridge` | SRDF, OMPL, RViz, ponts trajectoires / matériel pour la cellule Dexia |
| `mon_robot_description` | URDF / meshes du bras 6 DDL |

Le pipeline type documenté dans le code suit la chaîne : **CurrentState → OpenGripper → Connect(OMPL) → [Pick] → Connect(OMPL) → [Place] → ReturnHome**.

## 4. Intégration avec le reste du projet

- **Déclenchement vocal / scène** : publication sur le topic `/trigger_pick_place` (`std_msgs/String`) reconnue par le nœud pick & place en mode écoute.
- **Scripts** : `scripts/ros/launch_pick_place.sh`, `scripts/dexia/launch_dexia_pick_place.sh` ; détection du workspace via `scripts/lib/colcon_root.sh`.
- **Lancement simplifié** : `bash features/pick-and-place/run.sh`.

## 5. Mise en œuvre (points pour le rapport)

- Paramètres **déclarés dans le nœud** (groupes `arm`/`gripper`, distances d’approche, IK, nombre de solutions) pour la reproductibilité expérimentale.
- **Journalisation** : possibilité d’augmenter le niveau de log du nœud pick & place pour analyser les échecs de planification.

## 6. Exploitation

1. Sourcer ROS 2 et `install/setup.bash` du workspace.
2. Lancer la démo MoveIt / MTC (selon le guide : terminal RViz + terminal pick & place, ou launch unique selon configuration).
3. Observer le panneau **Motion Planning Tasks** dans RViz pour inspecter les étapes et exécuter une solution.

## 7. Limites et perspectives

- Les temps de planification peuvent être longs selon la complexité de la scène ; réglage des timeouts OMPL et du nombre de tentatives.
- Perspectives : calibration automatique des poses d’objets par vision, intégration continue des scénarios MTC.

## 8. Références dans le dépôt

- `src/mtc_tutorial/` (sources C++, `launch/`, `scripts/`)
- `src/dexia_pick_and_place/`
- `docs/GUIDE_LANCEMENT.md`
- `features/pick-and-place/README.md`
