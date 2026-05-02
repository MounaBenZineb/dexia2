# Manette / gamepad (ESP32 → Arduino)

Firmware et script PC pour piloter le bras via **joysticks** (projet Manette).

## Emplacement

- **`firmware/`** — sources embarquées : `Manette/Manette/codeEsp32/`, `codeArduino/`, `robot_bridge.py` (pont série).

Les chemins COM dans `robot_bridge.py` sont à adapter sous Windows ; sous Linux, utiliser `/dev/ttyUSB*` ou `/dev/ttyACM*`.

Pont PC (depuis la racine du workspace MoveIt) :

```bash
python3 features/manette-gamepad/firmware/Manette/Manette/robot_bridge.py
```

## ROS

La manette n’est pas un nœud ROS dans ce dépôt : elle envoie des commandes série vers l’Arduino du bras, en parallèle ou complément des stacks `moveit_bridge` / interface graphique.
