# Interface graphique DeXia

Application **PySide6** (commande joints, Blockly, visualisation 3D, liaison série optionnelle, ROS 2 / MoveIt optionnel).

## Emplacement du code

- **Application** : `applications/interface-graphique/` (dépôt `dexia_final` : `interface_dexia/`, `image/`, etc.)

## Lancer

```bash
bash features/interface-graphique/run.sh
```

Ou manuellement :

```bash
cd ~/Desktop/ws_moveit/applications/interface-graphique/interface_dexia
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=77
export DEXIA_WORKSPACE=$HOME/Desktop/ws_moveit
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py
```

Voir aussi `applications/interface-graphique/interface_dexia/README.md`.
