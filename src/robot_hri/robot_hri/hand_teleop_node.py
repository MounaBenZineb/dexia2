#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import cv2
import mediapipe as mp
import numpy as np
import time
import os

from mediapipe.tasks import python
from mediapipe.tasks.python import vision
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# Hardcoded hand connections to avoid MediaPipe version compatibility issues
# (Matches mp.solutions.hands.HAND_CONNECTIONS)
HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),      # Thumb
    (0, 5), (5, 6), (6, 7), (7, 8),      # Index
    (9, 10), (10, 11), (11, 12),         # Middle
    (13, 14), (14, 15), (15, 16),        # Ring
    (17, 18), (18, 19), (19, 20),        # Pinky
    (5, 9), (9, 13), (13, 17), (0, 17)   # Palm
]

class HandTeleopNode(Node):
    def __init__(self):
        super().__init__('hand_teleop_node')
        self.publisher_pose = self.create_publisher(PoseStamped, 'target_hand_pose', 10)
        self.publisher_image = self.create_publisher(Image, 'hand_camera_image', 10)
        self.publisher_gripper = self.create_publisher(String, 'gripper_command', 10)
        self.bridge = CvBridge()
        
        # State machine variables
        self.tracking_enabled = True        # Enabled by default for ease of use
        self.waiting_for_release = False    # To detect release of gesture
        self.last_gesture = "None"
        self.exit_signal = False
        
        # Landmarker options
        model_path = os.path.expanduser('~/ws_moveit/src/robot_hri/models/hand_landmarker.task')
        base_options = python.BaseOptions(model_asset_path=model_path)
        options = vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=vision.RunningMode.LIVE_STREAM,
            num_hands=1,
            result_callback=self.hand_result_callback
        )
        self.landmarker = vision.HandLandmarker.create_from_options(options)
        
        # Camera
        self.cap = cv2.VideoCapture(0)
        if not self.cap.isOpened():
            self.get_logger().error("ERREUR : Caméra non détectée.")
        
        self.latest_img = None
        self.create_timer(0.05, self.process_frame)
        self.get_logger().info("Système de Téléopération Gesture-Control Prêt !")

    def detect_gesture(self, hand_lms):
        def is_up(tip_idx, mid_idx):
            return hand_lms[tip_idx].y < hand_lms[mid_idx].y

        ix_up = is_up(8, 6)
        mi_up = is_up(12, 10)
        ri_up = is_up(16, 14)
        pi_up = is_up(20, 18)
        
        # Thumb recognition
        th_tip = hand_lms[4]
        th_base = hand_lms[2]
        thumb_is_up = th_tip.y < th_base.y - 0.05 # significantly higher
        thumb_is_down = th_tip.y > th_base.y + 0.05 # significantly lower

        others_folded = not (ix_up or mi_up or ri_up or pi_up)
        all_up = ix_up and mi_up and ri_up and pi_up

        if thumb_is_up and others_folded:
            return "thumbs_up"
        if thumb_is_down and others_folded:
            return "thumbs_down"
        if others_folded:
            return "closed_fist"
        if all_up:
            return "open_palm"
        return "None"

    def hand_result_callback(self, result, output_image, timestamp_ms):
        if not result.hand_landmarks or self.latest_img is None:
            self.last_gesture = "None"
            return

        h, w, _ = self.latest_img.shape
        hand_lms = result.hand_landmarks[0]
        
        # 0. DETECTION
        gesture = self.detect_gesture(hand_lms)
        self.last_gesture = gesture

        # 1. Start/Stop Tracking Logic
        if gesture == "thumbs_up":
            self.waiting_for_release = True
        elif self.waiting_for_release:
            self.tracking_enabled = not self.tracking_enabled
            self.waiting_for_release = False
            self.get_logger().info(f"TRACKING MODE: {self.tracking_enabled}")
        
        # 2. Shutdown Logic
        if gesture == "thumbs_down":
            self.get_logger().info("SHUTDOWN REQUESTED - EXITING...")
            self.tracking_enabled = False
            self.exit_signal = True

        # 3. Gripper Control
        if gesture == "closed_fist":
            msg = String()
            msg.data = "close"
            self.publisher_gripper.publish(msg)
        elif gesture == "open_palm":
            msg = String()
            msg.data = "open"
            self.publisher_gripper.publish(msg)

        # 4. Movement Publishing
        if self.tracking_enabled and gesture != "thumbs_up":
            idx_tip = hand_lms[8]
            target_x = 0.4 + (idx_tip.z * -1.0)
            target_y = (0.5 - idx_tip.x) * 0.8
            target_z = (1.0 - idx_tip.y) * 0.6
            
            msg = PoseStamped()
            msg.header.frame_id = "world"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(target_x)
            msg.pose.position.y = float(target_y)
            msg.pose.position.z = float(target_z)
            msg.pose.orientation.w = 1.0
            self.publisher_pose.publish(msg)

        # 5. Visual Feedback (Connections)
        for connection in HAND_CONNECTIONS:
            idx1, idx2 = connection
            if idx1 < len(hand_lms) and idx2 < len(hand_lms):
                pt1 = (int(hand_lms[idx1].x * w), int(hand_lms[idx1].y * h))
                pt2 = (int(hand_lms[idx2].x * w), int(hand_lms[idx2].y * h))
                cv2.line(self.latest_img, pt1, pt2, (0, 255, 0), 2)

        # Draw landmarks
        for lm in hand_lms:
            cx, cy = int(lm.x * w), int(lm.y * h)
            cv2.circle(self.latest_img, (cx, cy), 5, (255, 255, 255), -1)
            cv2.circle(self.latest_img, (cx, cy), 5, (0, 0, 0), 1)

        # UI Text (Simple overlays without background box)
        cv2.putText(self.latest_img, f"GESTURE: {gesture}", (20, 30), 
                    cv2.FONT_HERSHEY_DUPLEX, 0.7, (255, 255, 255), 1)
        
        status_text = "TRACKING ACTIVE" if self.tracking_enabled else "STANDBY"
        status_color = (0, 255, 0) if self.tracking_enabled else (0, 0, 255)
        cv2.putText(self.latest_img, f"MODE: {status_text}", (20, 60), 
                    cv2.FONT_HERSHEY_DUPLEX, 0.7, status_color, 1)
        
        cv2.putText(self.latest_img, "ThumbsUp: Toggle Track | ThumbsDown: Quit", (20, 90), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    def process_frame(self):
        success, img = self.cap.read()
        if not success: return
        self.latest_img = cv2.flip(img, 1)
        
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(self.latest_img, cv2.COLOR_BGR2RGB))
        self.landmarker.detect_async(mp_image, int(time.time() * 1000))

        ros_image = self.bridge.cv2_to_imgmsg(self.latest_img, encoding="bgr8")
        self.publisher_image.publish(ros_image)
        
        cv2.imshow("Dexia Hand Control", self.latest_img)
        if cv2.waitKey(1) & 0xFF == ord('q') or self.exit_signal:
            time.sleep(1)
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = HandTeleopNode()
    try:
        rclpy.spin(node)
    except Exception as e:
        pass
    node.destroy_node()

if __name__ == '__main__':
    main()
