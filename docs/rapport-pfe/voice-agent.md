# Agent vocal DeXia (Gemini Live + ROS 2)

## 1. Contexte et objectif

La fonctionnalite **voice** permet de piloter DeXia a la voix avec un agent temps reel base sur **Gemini Live**.  
Deux modes sont utilises :

- **Mode conversation** : echange vocal sans mouvement robot.
- **Mode robot** : commande vocale -> topic ROS -> execution pick and place.

Le script principal est `src/mtc_tutorial/scripts/voice_agent_node.py`.

## 2. Pipeline fonctionnel

En mode robot, la chaine est la suivante :

1. Reconnaissance et interpretation de la commande vocale.
2. Publication de l'objet cible sur `/trigger_pick_place`.
3. Execution par `pick_place_node` (MoveIt / MTC).
4. Retour d'etat sur `/pick_place_execution_status` (`START`, `SUCCESS`, `FAILED...`).

Le launch utilise une seule pile `pick_place_demo.launch.py` pour eviter les doublons RViz / move_group.

## 3. Prerequis

- ROS 2 Humble installe.
- Workspace compile (`colcon build`).
- Cle Gemini valide (`GEMINI_API_KEY` ou fichier `.gemini_api_key` a la racine du workspace).
- Micro fonctionnel.

## 4. Commandes d'execution

### 4.1 Build du package

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
colcon build --mixin release --packages-select mtc_tutorial
source install/setup.bash
```

### 4.2 Configurer la cle API Gemini

Option A (variable d'environnement) :

```bash
export GEMINI_API_KEY="votre_cle_api"
```

Option B (fichier local au workspace) :

```bash
cd ~/Desktop/ws_moveit
printf "%s\n" "votre_cle_api" > .gemini_api_key
chmod 600 .gemini_api_key
```

### 4.3 Lancer en mode conversation (sans robot)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/mtc_tutorial/scripts/voice_agent_node.py
```

### 4.4 Lancer en mode robot (voice -> pick and place)

```bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/mtc_tutorial/scripts/voice_agent_node.py --with-robot
```

Ce mode lance automatiquement :

- `mtc_tutorial/pick_place_demo.launch.py` (une seule fenetre RViz),
- `move_group`,
- `pick_place_node` en ecoute du topic `/trigger_pick_place`.

## 5. Verification de bonne execution (preuves PFE)

### 5.1 Verifier les noeuds ROS actifs

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 node list
```

Attendus : noeuds contenant `move_group`, `rviz`, `pick_place`.

### 5.2 Observer le statut d'execution pick and place

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 topic echo /pick_place_execution_status
```

Attendus : messages du type :

- `START|...`
- `SUCCESS|...`
- `FAILED_PLAN|...` (si echec de planification)

### 5.3 Verifier la commande publiee

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
ros2 topic echo /trigger_pick_place
```

## 6. Variables utiles pour stabilite audio

```bash
export DEXIA_SD_CHUNK_IN=3200
export DEXIA_SD_HIGH_LATENCY=1
export DEXIA_SUPPRESS_ALSA_STDERR=1
```

Option voix TTS :

```bash
export DEXIA_TTS_VOICE="Kore"
```

## 7. Resultat attendu

En mode `--with-robot`, une commande vocale de type pick and place doit produire :

- publication sur `/trigger_pick_place`,
- retour `START` puis `SUCCESS` (ou `FAILED*`) sur `/pick_place_execution_status`,
- mouvement reel visible du bras dans RViz.
