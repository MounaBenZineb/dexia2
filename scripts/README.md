# Scripts shell

| Dossier | Contenu |
|---------|---------|
| `lib/colcon_root.sh` | Détection de la racine du workspace (`src/` + `install/` ou paquets Dexia) — sourcé par les autres scripts |
| `ros/` | Démos MoveIt / pick & place (`launch_demo.sh`, `launch_pick_place.sh`, …) |
| `hri/` | Téléop main, scènes (`run_arm_hand_teleop.sh`, …) |
| `dexia/` | Voix, pick Dexia (`launch_dexia_voice.sh`, `launch_dexia_pick_place.sh`) |

Les entrées **par fonctionnalité** (chemins courts + doc) : **`features/<nom>/run.sh`**.
