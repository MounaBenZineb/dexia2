# Procédure de Test Pick and Place - Gemini Robotics

Ce fichier contient les étapes nécessaires pour compiler, lancer et tester la tâche de tri intelligent du robot.

## 1. Recompiler le projet
Nécessaire après chaque modification du code source (C++ ou Python).

```bash
cd ~/ws_moveit
colcon build --packages-select mtc_tutorial robot_hri
source install/setup.bash
```

## 2. Relancer la simulation
Si une simulation est déjà en cours, arrêtez-la avec `Ctrl+C` dans son terminal, puis relancez :

```bash
cd ~/ws_moveit
./launch_hri_demo.sh
```

## 3. Tester le mouvement (Exemple : Tri à Droite)
Ouvrez un nouveau terminal et exécutez la commande suivante :

```bash
cd ~/ws_moveit
source install/setup.bash
ros2 topic pub --once /hri_command std_msgs/msg/String "{data: \"Range l'objet a droite\"}"
```

---
**Note :** Vous pouvez changer `"a droite"` par `"a gauche"` dans la commande pour tester l'autre direction. Le robot détectera automatiquement la cible grâce à l'analyse de Gemini.
