# Hand tracking (téléopération main)

Suivi de la main (**MediaPipe**), gestes, pont vers **MoveIt Servo** / commandes articulaires.

## Paquet ROS

- `src/robot_hri/` — `hand_teleop_node`, `hand_bridge_node`, `hand_direct_joint_node`, launches `*_hand_teleop*.launch.py`

## Lancer

```bash
bash features/hand-tracking/run.sh
```

Équivalent : `bash scripts/hri/run_arm_hand_teleop.sh` (voir variables `enable_pick_place`, etc.).
