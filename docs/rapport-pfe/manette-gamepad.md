# Manette et gamepad (ESP32 → Arduino)

## 1. Contexte et problématique

Pour certaines démonstrations ou bancs d’essai, une **manette physique** (deux joysticks analogiques, boutons) offre un retour haptique et une courbe d’apprentissage plus familière qu’un clavier. Le défi est de **relier** la manette au contrôleur bas niveau du bras (souvent un **Arduino** qui pilote servomoteurs ou drivers) avec une **latence maîtrisée** et un protocole série simple, éventuellement en parallèle de la chaîne ROS.

## 2. Objectifs

- Lire les valeurs analogiques / numériques depuis une carte **ESP32** (USB ou Bluetooth).
- Les transmettre à l’**Arduino** du bras selon un format de trames documenté (ex. vitesses, angles, batch).
- Fournir un **script PC** (`robot_bridge.py`) configurable (ports COM sous Windows, `/dev/tty*` sous Linux).
- Documenter le **firmware** embarqué (sketches `.ino`) pour la reproductibilité du PFE.

## 3. Architecture technique

| Couche | Rôle |
|--------|------|
| Firmware ESP32 | Acquisition joysticks, envoi série vers le PC ou liaison BT |
| Script PC (`robot_bridge.py`) | Pont entre port manette et port Arduino (Python, `pyserial`) |
| Firmware Arduino | Interprétation des paquets, commande moteurs / servos, sécurités éventuelles |
| ROS (optionnel) | Le projet principal commande le bras via `moveit_bridge` / topics ; la manette peut coexister comme source série parallèle sur banc |

Les sources sont regroupées sous :

`features/manette-gamepad/firmware/Manette/Manette/`

## 4. Intégration avec le reste du projet

- Ce module est **hors colcon** : il n’est pas un paquet ROS à compiler avec `colcon build`, mais un **complément matériel** documenté dans la même arborescence que les fonctionnalités DeXia.
- Le reste du hardware commun (Arduino générique, meshes 3D) reste sous `hardware/` (voir `hardware/README.md`).

## 5. Mise en œuvre (points pour le rapport)

- Schéma **bloc** : Manette → ESP32 → (USB/BT) → PC → Arduino → Actionneurs.
- Protocole série : description des trames, fréquence d’envoi, gestion des erreurs (port occupé, timeout).
- **Calibration** : correspondance joystick → angles articulaires (gains, limites).

## 6. Exploitation

1. Flasher `codeEsp32.ino` et `codeArduino.ino` avec l’IDE Arduino / PlatformIO selon votre habitude.
2. Fermer le moniteur série sur le port utilisé.
3. Adapter les constantes `ESP32_USB_PORT`, `ARDUINO_PORT` (ou équivalent Linux) dans `robot_bridge.py`.
4. Exécuter : `python3 features/manette-gamepad/firmware/Manette/Manette/robot_bridge.py` depuis la racine du workspace.

## 7. Limites et perspectives

- Pas d’intégration ROS native dans ce sous-dossier : le rapport doit préciser le **contexte d’usage** (banc, démo, complément à l’interface graphique).
- Perspectives : nœud ROS `joy` + remapping vers `joint_command`, bouton d’arrêt d’urgence matériel.

## 8. Références dans le dépôt

- `features/manette-gamepad/README.md`
- `features/manette-gamepad/firmware/Manette/Manette/`
