# Hand tracking (téléopération main)

Suivi de la main (**MediaPipe**), gestes, pont vers **MoveIt Servo** / commandes articulaires.

## Paquet ROS

- `src/robot_hri/` — `hand_vision_node`, `hand_controller_node`, launches `dexia_hand_tracking.launch.py`, `arm_hand_teleop.launch.py`, etc.

## Lancer

```bash
bash features/hand-tracking/run.sh
```

Équivalent : `bash scripts/hri/run_arm_hand_teleop.sh` (voir variables `enable_pick_place`, etc.).
