-----------"Pour tester Handtracker with object ":

cd ~/Desktop/ws_moveit
bash scripts/hri/run_arm_hand_teleop.sh

--------------


-------------"Pour n'apparait pas lobjet juste appliquer cette commande" :

cd ~/Desktop/ws_moveit
ros2 launch robot_hri arm_hand_teleop.launch.py enable_pick_place:=false

-------------------------






---------------pour pick and place 

cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
colcon build --packages-select robot_hri mtc_tutorial
source install/setup.bash


terminale 1: 
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py


-----------terminale 2: 

cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mtc_tutorial pick_place_demo.launch.py


-----------terminale 3: 

cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub /trigger_pick_place std_msgs/msg/String "{data: 'box_blue_1|blue|right'}" -1


---------------------- test auto pick 

cd ~/Desktop/ws_moveit
source install/setup.bash
ros2 launch dexia_pick_and_place mtc_demo.launch.py






b-------------------uild project 

Pour compiler ou "build" l'intégralité de votre espace de travail proprement, voici la ligne de commande exacte. Vous devez l'exécuter dans un terminal :

bash
cd ~/Desktop/ws_moveit
colcon build
Pour gagner du temps quand vous modifiez un seul package (comme nous l'avons fait pour dexia_pick_and_place), vous pouvez dire à colcon de ne compiler que celui concerné :

bash
cd ~/Desktop/ws_moveit
colcon build --packages-select dexia_pick_and_place
N'oubliez pas, après chaque build, de recharger votre terminal pour qu'il prenne en compte les nouveaux fichiers avec cette commande avant de lancer votre test :

bash
source install/setup.bash



-------------pick and place selon formes/colors

CCommandes de test (copier/coller):

# 1) Build + env
cd ~/Desktop/ws_moveit
colcon build --packages-select mtc_tutorial
source /opt/ros/humble/setup.bash
source ~/Desktop/ws_moveit/install/setup.bash
export ROS_DOMAIN_ID=77

# 2) Lancer (IMPORTANT: ajouter spawn_all_slots:=true pour voir tous les objets)
# Terminal 1 - Lancement
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77

ros2 launch mtc_tutorial pick_place_demo.launch.py \
  use_fake_hardware:=true \
  use_rviz:=true \
  command:=listen \
  use_planning_scene_tables:=true \
  object_z:=0.1275 \
  place_z:=0.1275

# Version finale (tables mesh bois)
ros2 launch mtc_tutorial pick_place_demo.launch.py \
  use_rviz:=true \
  command:=listen \
  use_rviz_target_pose:=false \
  use_planning_scene_tables:=true \
  object_z:=0.1275 \
  place_z:=0.1275 \
  eef_link:=grasp_frame \
  attach_link:=grasp_frame

Dans un 2e terminal:

source /opt/ros/humble/setup.bash
cd ~/Desktop/ws_moveit
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=77

# Voici la commande ultra simple :
bash scripts/ros/commander.sh box_blue_1
bash scripts/ros/commander.sh cylinder_yellow_3
bash scripts/ros/commander.sh circle_blue_4
bash scripts/ros/commander.sh cylinder_green_5
bash scripts/ros/commander.sh triangle_red_6



# Résultat: Tous les 4 objets sont pick & place avec succès (vérifié dans les logs)
