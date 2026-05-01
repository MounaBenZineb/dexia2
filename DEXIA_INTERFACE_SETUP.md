# Interface DeXia — Setup Complet

## ✅ Installation Terminée

L'interface DeXia Robotics a été intégrée avec succès dans le workspace MoveIt.

---

## 📁 Structure

```
~/Desktop/ws_moveit/
├── dexia_interface/                    ← Repository cloné
│   └── interface_dexia/
│       ├── dexia_robot_interface/      ← Code Python UI
│       ├── configs/                    ← URDF, launch, YAML
│       └── requirements.txt            ← Dépendances Python
│
├── src/moveit_bridge/                  ← Package ROS2 bridge
├── src/mon_robot_description/          ← Description URDF du bras
│
├── launch_dexia_interface.sh           ← Lancer tout (1 terminal)
└── run_dexia_manual.sh                 ← Instructions manuelles
```

---

## 🚀 Lancement Rapide

### Option 1 — Automatique (1 terminal)
```bash
cd ~/Desktop/ws_moveit
./launch_dexia_interface.sh
```

### Option 2 — Manuel (3 terminaux)
```bash
./run_dexia_manual.sh
```
Puis suivre les instructions affichées.

---

## 🎮 Modes de Fonctionnement

### Mode Simulation (Fake Hardware)
```bash
ros2 launch moveit_bridge dexia_moveit_stack.launch.py use_fake_hardware:=true
```

### Mode Hardware Réel (Arduino + Servos)
```bash
ros2 launch moveit_bridge dexia_moveit_stack.launch.py use_fake_hardware:=false
```

---

## 🔧 Détails Techniques

### Interface Python (PySide6)
- **Visualisation 3D** : OpenGL ( bras 6 axes)
- **Programmation** : Blockly (style Niryo Studio)
- **Contrôle** : Sliders temps réel + trajectoires

### Bridge ROS2
- **Topics** : `/dexia/command/joints`, `/dexia/state/joints`
- **Actions** : `FollowJointTrajectory` pour bras et pince
- **Format Arduino** : `"J1:90.00,J2:45.00,..."` (degrés)

### Intégration MoveIt
- Planification avec OMPL (RRTConnect)
- Inverse Kinematics avec KDL/TRAC-IK
- Compatible avec `mtc_tutorial` pick & place

---

## 📋 Commandes Utiles

### Vérifier les packages
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 pkg list | grep dexia
```

### Relancer seulement l'interface
```bash
cd ~/Desktop/ws_moveit/dexia_interface/interface_dexia
python3 dexia_robot_interface/main.py
```

### Forcer X11 (si Wayland cause des problèmes)
```bash
DEXIA_FORCE_X11=1 QT_QPA_PLATFORM=xcb python3 dexia_robot_interface/main.py
```

---

## 🔗 Liens avec Pick & Place MTC

L'interface peut fonctionner avec le pick & place existant :

**Terminal 1** : MoveIt + Interface
```bash
ros2 launch moveit_bridge dexia_moveit_stack.launch.py
```

**Terminal 2** : Pick & Place MTC
```bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```

**Terminal 3** : Interface DeXia
```bash
python3 dexia_interface/interface_dexia/dexia_robot_interface/main.py
```

---

## ⚙️ Calibration (Hardware Réel)

Les offsets de calibration sont dans :
```
src/moveit_bridge/config/dexia_calibration.yaml
```

Mapping servos (PCA9685) :
| Joint | Canal Servo |
|-------|-------------|
| joint_1 | 0 |
| joint_2 | 1 |
| joint_3 | 3 |
| joint_4 | 4 |
| joint_5 | 5 |
| joint_6 | 6 |
| joint_7_left (pince) | 7 |
| mirror joint_2 | 2 |

---

*Setup complet réalisé le 30 Avril 2026*
