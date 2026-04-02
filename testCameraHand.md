# Guide de Test : Téléopération du Robot par la Main (Style Photo)

Ce fichier contient toutes les étapes pour piloter le bras Panda avec votre main via la caméra.

## 1. Compilation du Projet
À faire après chaque modification importante du code.
```bash
cd ~/ws_moveit
colcon build --packages-select mtc_tutorial robot_hri
source install/setup.bash
```

## 2. Terminal 1 : Le Robot (MoveIt 2)
Lance la simulation et le bras Panda.
```bash
cd ~/ws_moveit
source install/setup.bash
./launch_hri_demo.sh
```

## 3. Terminal 2 : Le Suiveur (Pont Vision->Robot)
Il transforme les coordonnées de la main en mouvements pour le robot.
```bash
cd ~/ws_moveit
source install/setup.bash
ros2 run robot_hri hand_follower_node
```

## 4. Terminal 3 : La Vision IA (Caméra)
Allume votre webcam et détecte votre main (Rendu avancé).
```bash
cd ~/ws_moveit
source install/setup.bash
export DISPLAY=:0
ros2 run robot_hri hand_teleop_node
```

## 5. Configuration RViz
Pour voir la caméra DANS la fenêtre du robot :
- Cliquer sur **[Add]** en bas à gauche.
- Choisir **Image**.
- Régler **Image Topic** sur : `/hand_camera_image`.
- Lever votre **index** devant la caméra.

---
**Note :** Si vous êtes sur VirtualBox, n'oubliez pas d'activer votre Webcam dans les menus "Périphériques -> Webcams".
