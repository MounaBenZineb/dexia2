# 🚀 Guide du système d'Interaction Humain-Robot (HRI)

Le projet est maintenant configuré avec :
1.  🗣️ **Speech Engine (pyttsx3)** : Syntèse vocale de haute qualité.
2.  📟 **Status Monitor** : Traduit les événements ROS en paroles naturelles.
3.  ⚙️ **MTC (MoveIt Task Constructor)** : Modifié pour avertir à chaque étape importante (Prise, Dépose, etc.).
4.  🤖 **Gemini AI Readiness** : Architecture prête pour l'IA Google Gemini Robotics-ER.

## 🏁 Démarrage rapide

### 1. Sourcing de l'environnement
Assurez-vous d'avoir sourcé ROS Humble et votre workspace :
```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 2. Lancer le robot (MoveIt Panda)
Dans un premier terminal :
```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py 
```

### 3. Lancer le système HRI (Parole & Monitoring)
Dans un deuxième terminal :
```bash
ros2 launch robot_hri robot_hri.launch.py
```

### 4. Lancer la tâche de Pick & Place (via Launch)
Dans un troisième terminal :
```bash
ros2 launch mtc_tutorial pick_place_demo.launch.py
```
*Le nœud s'initialisera et attendra l'ordre de Gemini.*

### 5. Envoyer la commande textuelle (Le déclencheur)
Dans un quatrième terminal :
```bash
ros2 topic pub /hri_command std_msgs/msg/String "{data: 'Gemini, range cet objet s'il te plait'}" -1
```

## 🎙️ Ce que le robot dira :

- **Initialisation :** *"Initialisation du robot en cours"*
- **Détection :** *"Objet détecté avec succès"*
- **Prise :** *"Prise de l'objet en cours"*
- **Dépose :** *"Dépose de l'objet en cours"*
- **Réussite :** *"Mission accomplie, tâche terminée"*

## 📂 Structure du dossier `robot_hri`

- `/robot_hri` : Nœuds Python (Speech, Gemini Manager).
- `/launch` : Fichier de démarrage complet.
- `/web_dashboard` : Dashboard moderne (Nécessite `rosbridge_suite`).

---

> [!TIP]
> Pour utiliser le **Dashboard Web**, installez `rosbridge_suite` :
> `sudo apt update && sudo apt install ros-humble-rosbridge-suite`
> Puis ouvrez `index.html` dans un navigateur.
