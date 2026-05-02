#!/usr/bin/env python3
import sys
import os
from pathlib import Path

_WS = Path(__file__).resolve().parents[2]

print("--- DIAGNOSTIC SCRIPT FOR ROBOT HRI ---")

# Check ROS 2
try:
    import rclpy
    print("[OK] rclpy est présent.")
except ImportError:
    print("[ERR] rclpy manquant. Avez-vous sourcé /opt/ros/humble/setup.bash ?")

# Check OpenCV
try:
    import cv2
    print(f"[OK] OpenCV est présent ({cv2.__version__}).")
    cap = cv2.VideoCapture(0)
    if cap.isOpened():
        print("[OK] Caméra /dev/video0 est accessible.")
        cap.release()
    else:
        print("[WRN] Caméra /dev/video0 inaccessible. Vérifiez VirtualBox (Périphériques -> Webcams).")
except ImportError:
    print("[ERR] OpenCV (cv2) manquant.")

# Check MediaPipe
try:
    import mediapipe as mp
    print(f"[OK] MediaPipe est présent ({mp.__version__}).")
except ImportError:
    print("[ERR] MediaPipe manquant. Installez-le avec : pip install mediapipe")

# Check Model File
model_path = str(_WS / 'src/robot_hri/models/hand_landmarker.task')
if os.path.exists(model_path):
    print(f"[OK] Modèle trouvé : {model_path}")
else:
    print(f"[ERR] Modèle ABSENT : {model_path}")

# Check Workspace Source
ros_pkg_path = os.environ.get('ROS_PACKAGE_PATH', '')
if 'ws_moveit' in ros_pkg_path:
    print("[OK] Workspace ws_moveit est sourcé.")
else:
    print(f"[WRN] Workspace ws_moveit n'est PAS sourcé ! Tapez : source {_WS}/install/setup.bash")

print("----------------------------------------")
