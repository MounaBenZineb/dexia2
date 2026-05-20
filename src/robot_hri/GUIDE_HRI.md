# Guide du système d'interaction humain-robot (HRI)

Le paquet `robot_hri` fournit notamment le **suivi de statut** (`status_monitor`), la **téléopération main** et les nœuds de **scène**.

## Démarrage rapide

### 1. Sourcing

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 2. Robot (MoveIt Panda)

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

### 3. HRI (monitoring des statuts)

```bash
ros2 launch robot_hri robot_hri.launch.py
```

Les messages reçus sur le topic `robot_status` sont journalisés par `status_monitor`.

### 4. Pick & place MTC

```bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

### 5. Déclencher une tâche (exemple)

Publication d'un identifiant d'objet valide pour le nœud pick & place (voir les logs du nœud pour le catalogue exact) :

```bash
ros2 topic pub /trigger_pick_place std_msgs/msg/String "{data: 'box_blue_1'}" -1
```

## Structure utile

- `robot_hri/` : nœuds Python (main, scène, statut).
- `launch/` : `robot_hri.launch.py`.
- `web_dashboard/` : supervision via rosbridge (statuts).
