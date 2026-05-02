# Fonctionnalités DeXia — carte du dépôt

Chaque dossier regroupe **la doc, les lanceurs** et (le cas échéant) le **matériel** liés à une fonctionnalité. Le code ROS reste sous `src/` (convention **colcon**).

**Rédaction rapport de PFE** : fiches détaillées (contexte, objectifs, architecture, mise en œuvre, limites) dans [`docs/rapport-pfe/`](../docs/rapport-pfe/README.md).

| Dossier | Rôle | Backend ROS / code |
|--------|------|---------------------|
| [interface-graphique](interface-graphique/) | Application PySide6 (sliders, blocs, 3D, ROS optionnel) | `applications/interface-graphique/` |
| [pick-and-place](pick-and-place/) | MoveIt Task Constructor, démos pick & place | `src/mtc_tutorial/`, `src/dexia_pick_and_place/` |
| [hand-tracking](hand-tracking/) | Téléop main (MediaPipe), ponts vers MoveIt | `src/robot_hri/` |
| [gemini-voice](gemini-voice/) | Voix + Gemini, déclenchement scène | `src/mtc_tutorial/scripts/voice_agent_node.py`, `src/robot_hri/` |
| [manette-gamepad](manette-gamepad/) | Firmware ESP32 / Arduino, script pont série | `firmware/` (ex-`hardware/gamepad`) |

Autres emplacements utiles :

- **Stack MoveIt / pont contrôleurs** : `src/moveit_bridge/`, `src/mon_robot_description/`
- **Scripts shell partagés** : `scripts/ros/`, `scripts/hri/`, `scripts/dexia/`
- **Hardware divers** : `hardware/arduino/`, `hardware/meshes-3d/`

Depuis la racine du workspace : `bash features/<nom>/run.sh` (voir chaque README).
