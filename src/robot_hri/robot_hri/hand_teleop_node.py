#!/usr/bin/env python3
"""Hand tracker node inspired by FrankaTeleop's handcv pipeline.

Publishes:
  - /waypoint (PoseStamped): hand centroid in image/depth space
  - /right_gesture (String): one of Thumb_Up, Thumb_Down, Closed_Fist, Open_Palm, None
  - /hand_camera_image (Image): annotated camera frame
"""

import math
import os
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision as mp_vision
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

# Hand connections hardcoded for compatibility across MediaPipe versions.
def _workspace_root_for_models() -> str:
    """Colcon workspace root: repo layout, then DEXIA_WORKSPACE, then ~/Desktop/ws_moveit (user home)."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "src" / "robot_hri").is_dir():
            return str(parent)
    env = os.environ.get("DEXIA_WORKSPACE", "").strip()
    if env:
        return str(Path(env).expanduser().resolve())
    return str(Path.home() / "Desktop" / "ws_moveit")


class _EmaScalar:
    """Filtre passe-bas simple anti-tremblement."""

    def __init__(self, alpha: float) -> None:
        self.alpha = max(0.01, min(1.0, alpha))
        self._v: Optional[float] = None

    def update(self, value: float) -> float:
        if self._v is None:
            self._v = float(value)
        else:
            self._v = self.alpha * float(value) + (1.0 - self.alpha) * self._v
        return self._v

    def reset(self) -> None:
        self._v = None


class _EmaAngle:
    """EMA sur angle (wrap -pi..pi)."""

    def __init__(self, alpha: float) -> None:
        self.alpha = max(0.01, min(1.0, alpha))
        self._v: Optional[float] = None

    def update(self, angle: float) -> float:
        if self._v is None:
            self._v = float(angle)
            return self._v
        delta = float(angle) - self._v
        while delta > math.pi:
            delta -= 2.0 * math.pi
        while delta < -math.pi:
            delta += 2.0 * math.pi
        self._v += self.alpha * delta
        return self._v

    def reset(self) -> None:
        self._v = None


HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (9, 10), (10, 11), (11, 12),
    (13, 14), (14, 15), (15, 16),
    (17, 18), (18, 19), (19, 20),
    (5, 9), (9, 13), (13, 17), (0, 17),
]


class HandTeleopNode(Node):
    def __init__(self) -> None:
        super().__init__('hand_teleop_node')

        self.declare_parameter('use_ros_camera', False)
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('num_hands', 1)
        self.declare_parameter('show_window', True)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('camera_image_topic', 'hand_camera_image')
        self.declare_parameter('legacy_image_topic', 'cv_image')
        self.declare_parameter('publish_legacy_image_topic', True)
        # Fallback depth proxy when no depth stream is available.
        self.declare_parameter('depth_proxy_mm_offset', 350.0)
        self.declare_parameter('depth_proxy_mm_per_unit', 1200.0)
        # Lissage waypoint (0.10 = très stable, 0.45 = plus réactif)
        self.declare_parameter('waypoint_smooth_alpha', 0.12)
        self.declare_parameter('waypoint_tilt_smooth_alpha', 0.10)
        self.declare_parameter('min_tracking_confidence', 0.65)

        self.use_ros_camera = bool(self.get_parameter('use_ros_camera').value)
        self.camera_index = int(self.get_parameter('camera_index').value)
        self.color_topic = str(self.get_parameter('color_topic').value)
        self.depth_topic = str(self.get_parameter('depth_topic').value)
        self.num_hands = int(self.get_parameter('num_hands').value)
        self.show_window = bool(self.get_parameter('show_window').value)
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.camera_image_topic = str(self.get_parameter('camera_image_topic').value)
        self.legacy_image_topic = str(self.get_parameter('legacy_image_topic').value)
        self.publish_legacy_image_topic = bool(
            self.get_parameter('publish_legacy_image_topic').value
        )
        self.depth_proxy_mm_offset = float(
            self.get_parameter('depth_proxy_mm_offset').value
        )
        self.depth_proxy_mm_per_unit = float(
            self.get_parameter('depth_proxy_mm_per_unit').value
        )
        smooth_pos = float(self.get_parameter('waypoint_smooth_alpha').value)
        smooth_tilt = float(self.get_parameter('waypoint_tilt_smooth_alpha').value)
        self._min_track_conf = float(self.get_parameter('min_tracking_confidence').value)
        self._ema_cx = _EmaScalar(smooth_pos)
        self._ema_cy = _EmaScalar(smooth_pos)
        self._ema_z = _EmaScalar(smooth_pos)
        self._ema_pitch = _EmaAngle(smooth_tilt)
        self._ema_roll = _EmaAngle(smooth_tilt)

        self.publisher_waypoint = self.create_publisher(PoseStamped, 'waypoint', 10)
        self.publisher_gesture = self.create_publisher(String, 'right_gesture', 10)
        self._prev_gesture = 'None'
        self.publisher_image = self.create_publisher(Image, self.camera_image_topic, 10)
        self.publisher_legacy_image: Optional[object] = None
        if self.publish_legacy_image_topic:
            self.publisher_legacy_image = self.create_publisher(
                Image, self.legacy_image_topic, 10
            )

        self.bridge = CvBridge()
        self.latest_color: Optional[np.ndarray] = None
        self.latest_depth: Optional[np.ndarray] = None
        # Référence distance caméra (mm) : waypoint.z augmente quand la main se rapproche
        self._depth_distance_ref_mm: Optional[float] = None

        self.cap: Optional[cv2.VideoCapture] = None
        if self.use_ros_camera:
            self.create_subscription(Image, self.color_topic, self.color_image_callback, 10)
            self.create_subscription(Image, self.depth_topic, self.depth_image_callback, 10)
            self.get_logger().info(
                f'Using ROS camera topics: color={self.color_topic}, depth={self.depth_topic}'
            )
        else:
            self.cap = cv2.VideoCapture(self.camera_index)
            if not self.cap.isOpened():
                self.get_logger().error(
                    f'Unable to open webcam index {self.camera_index}. Set use_ros_camera:=true if needed.'
                )
            else:
                self.get_logger().info(f'Using local webcam index {self.camera_index}')

        self.gesture_recognizer = None
        self.hand_landmarker = None
        self._init_mediapipe()

        period = max(1.0 / max(publish_rate_hz, 1.0), 0.01)
        self.create_timer(period, self.process_frame)

        mode = 'GestureRecognizer' if self.gesture_recognizer is not None else 'HandLandmarker+rules'
        legacy_msg = (
            f", legacy_image_topic={self.legacy_image_topic}"
            if self.publish_legacy_image_topic
            else ''
        )
        self.get_logger().info(
            f'Hand tracker ready ({mode}). image_topic={self.camera_image_topic}{legacy_msg}'
        )

    def _candidate_model_paths(self, filename: str) -> List[str]:
        candidates: List[str] = []

        try:
            share_dir = get_package_share_directory('robot_hri')
            candidates.append(os.path.join(share_dir, 'models', filename))
        except Exception:
            pass

        workspace_root = _workspace_root_for_models()
        candidates.append(os.path.join(workspace_root, 'src', 'robot_hri', 'models', filename))
        candidates.append(
            os.path.join(workspace_root, 'src', 'FrankaTeleop', 'handcv', 'config', filename)
        )

        return candidates

    def _resolve_existing_path(self, paths: Sequence[str]) -> Optional[str]:
        for path in paths:
            if path and os.path.exists(path):
                return path
        return None

    def _init_mediapipe(self) -> None:
        gesture_model = self._resolve_existing_path(
            self._candidate_model_paths('gesture_recognizer.task')
        )

        track_conf = self._min_track_conf
        if gesture_model is not None:
            base_options = mp_python.BaseOptions(model_asset_path=gesture_model)
            options = mp_vision.GestureRecognizerOptions(
                base_options=base_options,
                running_mode=mp_vision.RunningMode.IMAGE,
                num_hands=self.num_hands,
                min_hand_detection_confidence=track_conf,
                min_hand_presence_confidence=track_conf,
                min_tracking_confidence=track_conf,
            )
            self.gesture_recognizer = mp_vision.GestureRecognizer.create_from_options(options)
            self.get_logger().info(f'Loaded MediaPipe gesture model: {gesture_model}')
            return

        hand_model = self._resolve_existing_path(self._candidate_model_paths('hand_landmarker.task'))
        if hand_model is None:
            self.get_logger().error(
                'No MediaPipe model found (gesture_recognizer.task or hand_landmarker.task).'
            )
            return

        base_options = mp_python.BaseOptions(model_asset_path=hand_model)
        options = mp_vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=mp_vision.RunningMode.IMAGE,
            num_hands=self.num_hands,
            min_hand_detection_confidence=track_conf,
            min_hand_presence_confidence=track_conf,
            min_tracking_confidence=track_conf,
        )
        self.hand_landmarker = mp_vision.HandLandmarker.create_from_options(options)
        self.get_logger().warn(
            f'Gesture recognizer model not found. Falling back to hand-landmark rules: {hand_model}'
        )

    def color_image_callback(self, msg: Image) -> None:
        self.latest_color = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def depth_image_callback(self, msg: Image) -> None:
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def _normalize_gesture_name(self, name: str) -> str:
        clean = name.strip().replace(' ', '_')
        mapping = {
            'Thumb_Up': 'Thumb_Up',
            'Thumb_Down': 'Thumb_Down',
            'Closed_Fist': 'Closed_Fist',
            'Open_Palm': 'Open_Palm',
            'None': 'None',
        }
        return mapping.get(clean, 'None')

    def _manual_gesture_detection(self, hand_lms) -> str:
        """Rule-based gestures when only HandLandmarker is available (no .task model).

        MediaPipe y grows downward. A finger « extended up » on screen has tip.y < pip.y.
        A fist folds fingers: tips are not « up » relative to their PIP.

        Important: the old thumb rule (tip vs MCP only) misclassified **closed fists** as
        Thumb_Up because a curled thumb can still sit above the MCP in image space.
        Thumb_Up / Thumb_Down therefore require a **fully extended thumb chain** (tip→IP→MCP).
        """

        def finger_screen_up(tip_idx: int, pip_idx: int) -> bool:
            return hand_lms[tip_idx].y < hand_lms[pip_idx].y

        index_up = finger_screen_up(8, 6)
        middle_up = finger_screen_up(12, 10)
        ring_up = finger_screen_up(16, 14)
        pinky_up = finger_screen_up(20, 18)

        t_tip = hand_lms[4]
        t_ip = hand_lms[3]
        t_mcp = hand_lms[2]

        others_folded = not (index_up or middle_up or ring_up or pinky_up)
        all_four_up = index_up and middle_up and ring_up and pinky_up

        if all_four_up:
            return 'Open_Palm'

        # Strict thumb poses: whole chain aligned « up » or « down » on the image.
        thumb_chain_up = (
            t_tip.y < t_ip.y - 0.032
            and t_ip.y < t_mcp.y - 0.018
        )
        thumb_chain_down = (
            t_tip.y > t_ip.y + 0.032
            and t_ip.y > t_mcp.y + 0.018
        )

        if others_folded and thumb_chain_up:
            return 'Thumb_Up'
        if others_folded and thumb_chain_down:
            return 'Thumb_Down'
        if others_folded:
            return 'Closed_Fist'

        return 'None'

    def _find_right_hand_index(self, handedness_list) -> Optional[int]:
        if not handedness_list:
            return 0

        for index, handedness in enumerate(handedness_list):
            if handedness and handedness[0].category_name.lower() == 'right':
                return index

        # Mirror view can swap labels. Fall back to first detected hand.
        return 0

    def _compute_centroid(self, hand_lms, image_shape: Tuple[int, int, int]) -> Tuple[float, float]:
        """Compute the centroid using Landmark 9 (Middle finger MCP) as the 'center'."""
        h, w = image_shape[:2]
        # Using landmark 9 as the 'center point' requested by user.
        lm = hand_lms[9]
        return float(lm.x * w), float(lm.y * h)

    def _get_depth_mm(self, depth_image: Optional[np.ndarray], cx: float, cy: float) -> Optional[float]:
        if depth_image is None:
            return None

        h, w = depth_image.shape[:2]
        ix = int(np.clip(round(cx), 0, max(w - 1, 0)))
        iy = int(np.clip(round(cy), 0, max(h - 1, 0)))

        depth_value = float(depth_image[iy, ix])
        if not np.isfinite(depth_value) or depth_value <= 0.0:
            return None

        # RealSense is usually in mm (uint16). Some pipelines use meters.
        if depth_value < 10.0:
            return depth_value * 1000.0
        return depth_value

    def _to_proximity_mm(self, distance_mm: float) -> float:
        """Convertit distance caméra (mm) en proximité : plus grand = main plus proche."""
        if self._depth_distance_ref_mm is None:
            self._depth_distance_ref_mm = distance_mm
        return self.depth_proxy_mm_offset + (self._depth_distance_ref_mm - distance_mm)

    def _reset_depth_reference(self) -> None:
        self._depth_distance_ref_mm = None

    def _reset_waypoint_smoothers(self) -> None:
        self._ema_cx.reset()
        self._ema_cy.reset()
        self._ema_z.reset()
        self._ema_pitch.reset()
        self._ema_roll.reset()

    def _draw_landmarks(self, image: np.ndarray, hand_landmarks_list, handedness_list) -> np.ndarray:
        annotated = np.copy(image)
        if not hand_landmarks_list:
            return annotated

        for idx, hand_landmarks in enumerate(hand_landmarks_list):
            h, w = annotated.shape[:2]
            for idx_a, idx_b in HAND_CONNECTIONS:
                if idx_a >= len(hand_landmarks) or idx_b >= len(hand_landmarks):
                    continue
                a = hand_landmarks[idx_a]
                b = hand_landmarks[idx_b]
                pt_a = (int(a.x * w), int(a.y * h))
                pt_b = (int(b.x * w), int(b.y * h))
                cv2.line(annotated, pt_a, pt_b, (0, 255, 0), 2)

            for lm in hand_landmarks:
                px = int(lm.x * w)
                py = int(lm.y * h)
                cv2.circle(annotated, (px, py), 4, (255, 255, 255), -1)
                cv2.circle(annotated, (px, py), 4, (0, 0, 0), 1)

            if handedness_list and idx < len(handedness_list) and handedness_list[idx]:
                label = handedness_list[idx][0].category_name
                xs = [lm.x for lm in hand_landmarks]
                ys = [lm.y for lm in hand_landmarks]
                text_x = int(min(xs) * annotated.shape[1])
                text_y = int(min(ys) * annotated.shape[0]) - 12
                cv2.putText(
                    annotated,
                    label,
                    (text_x, max(text_y, 20)),
                    cv2.FONT_HERSHEY_DUPLEX,
                    0.7,
                    (88, 205, 54),
                    1,
                    cv2.LINE_AA,
                )

        return annotated

    @staticmethod
    def _hand_pitch_rad(hand_lms) -> float:
        """Inclinaison avant/arrière (vers caméra = angle positif)."""
        w = hand_lms[0]
        m = hand_lms[9]
        tip = hand_lms[12]
        # Doigts vers la caméra : z plus petit que le poignet
        dz = 0.55 * float(w.z - m.z) + 0.45 * float(w.z - tip.z)
        dy = 0.55 * float(m.y - w.y) + 0.45 * float(tip.y - w.y)
        return float(math.atan2(dz, dy + 1e-6))

    @staticmethod
    def _hand_roll_rad(hand_lms) -> float:
        """Inclinaison gauche/droite dans le plan image."""
        w = hand_lms[0]
        m = hand_lms[9]
        return float(math.atan2(m.x - w.x, m.y - w.y + 1e-6))

    @staticmethod
    def _finger_spread_norm(hand_lms) -> float:
        """Écartement pouce–auriculaire (0 = serré, ~1 = large)."""
        thumb = hand_lms[4]
        pinky = hand_lms[20]
        return float(math.hypot(thumb.x - pinky.x, thumb.y - pinky.y))

    def _publish_waypoint(
        self,
        cx: float,
        cy: float,
        depth_mm: float,
        *,
        hand_pitch_rad: float = 0.0,
        hand_roll_rad: float = 0.0,
        finger_spread: float = 0.0,
    ) -> None:
        waypoint = PoseStamped()
        waypoint.header.stamp = self.get_clock().now().to_msg()
        waypoint.header.frame_id = 'camera_color_optical_frame'
        waypoint.pose.position.x = float(cx)
        waypoint.pose.position.y = float(cy)
        waypoint.pose.position.z = float(depth_mm)
        # orientation.x = pitch (avant/arrière), .z = roll (gauche/droite), w = valid
        waypoint.pose.orientation.x = float(hand_pitch_rad)
        waypoint.pose.orientation.y = float(finger_spread)
        waypoint.pose.orientation.z = float(hand_roll_rad)
        waypoint.pose.orientation.w = 1.0
        self.publisher_waypoint.publish(waypoint)

    def _get_local_webcam_frame(self) -> Optional[np.ndarray]:
        if self.cap is None:
            return None

        ok, frame = self.cap.read()
        if not ok:
            return None

        return cv2.flip(frame, 1)

    def _get_ros_camera_frame(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        if self.latest_color is None:
            return None, None

        color = cv2.flip(self.latest_color, 1)
        depth = cv2.flip(self.latest_depth, 1) if self.latest_depth is not None else None
        return color, depth

    def process_frame(self) -> None:
        if self.gesture_recognizer is None and self.hand_landmarker is None:
            return

        depth_image = None
        if self.use_ros_camera:
            frame, depth_image = self._get_ros_camera_frame()
        else:
            frame = self._get_local_webcam_frame()

        if frame is None:
            return

        rgb_image = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_image)

        if self.gesture_recognizer is not None:
            detection_result = self.gesture_recognizer.recognize(mp_image)
            hand_landmarks_list = detection_result.hand_landmarks
            handedness_list = detection_result.handedness
        else:
            detection_result = self.hand_landmarker.detect(mp_image)
            hand_landmarks_list = detection_result.hand_landmarks
            handedness_list = detection_result.handedness

        right_index = self._find_right_hand_index(handedness_list)
        right_gesture = 'None'
        centroid = None
        depth_mm = None

        if (
            hand_landmarks_list
            and right_index is not None
            and 0 <= right_index < len(hand_landmarks_list)
        ):
            right_hand = hand_landmarks_list[right_index]
            centroid = self._compute_centroid(right_hand, frame.shape)

            if self.gesture_recognizer is not None:
                if detection_result.gestures and right_index < len(detection_result.gestures):
                    if detection_result.gestures[right_index]:
                        gesture_name = detection_result.gestures[right_index][0].category_name
                        right_gesture = self._normalize_gesture_name(gesture_name)
            else:
                right_gesture = self._manual_gesture_detection(right_hand)

            dist_mm = self._get_depth_mm(depth_image, centroid[0], centroid[1])
            if dist_mm is not None:
                # Capteur depth : distance diminue quand la main s'approche -> proximité croissante
                depth_mm = self._to_proximity_mm(dist_mm)
            else:
                # Proxy MediaPipe : z plus petit = plus proche -> -z augmente la proximité
                # z MediaPipe : plus petit = plus proche caméra
                z_wrist = -float(right_hand[0].z)
                z_palm = -float(right_hand[9].z)
                z_mid = -float(right_hand[13].z)
                z_proxy = 0.45 * z_wrist + 0.35 * z_palm + 0.20 * z_mid
                depth_mm = self.depth_proxy_mm_offset + (
                    z_proxy * self.depth_proxy_mm_per_unit
                )
            depth_mm = max(20.0, float(depth_mm))

            cx_s = self._ema_cx.update(centroid[0])
            cy_s = self._ema_cy.update(centroid[1])
            z_s = self._ema_z.update(depth_mm)
            pitch_s = self._ema_pitch.update(self._hand_pitch_rad(right_hand))
            roll_s = self._ema_roll.update(self._hand_roll_rad(right_hand))
            self._publish_waypoint(
                cx_s,
                cy_s,
                z_s,
                hand_pitch_rad=pitch_s,
                hand_roll_rad=roll_s,
                finger_spread=self._finger_spread_norm(right_hand),
            )

        annotated = self._draw_landmarks(frame, hand_landmarks_list, handedness_list)

        # ── Draw center reference crosshair (initial state) ─────────
        img_h, img_w = annotated.shape[:2]
        cx_ref, cy_ref = img_w // 2, img_h // 2
        cross_sz = 22
        ref_color = (0, 255, 255)  # cyan
        cv2.line(annotated, (cx_ref - cross_sz, cy_ref),
                 (cx_ref + cross_sz, cy_ref), ref_color, 2)
        cv2.line(annotated, (cx_ref, cy_ref - cross_sz),
                 (cx_ref, cy_ref + cross_sz), ref_color, 2)
        cv2.circle(annotated, (cx_ref, cy_ref), 8, ref_color, 2)
        cv2.putText(annotated, 'CENTRE',
                    (cx_ref + 14, cy_ref - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, ref_color, 1, cv2.LINE_AA)

        # Draw displacement line from center to hand centroid
        if centroid is not None:
            cx_hand_i = int(centroid[0])
            cy_hand_i = int(centroid[1])
            cv2.line(annotated, (cx_ref, cy_ref),
                     (cx_hand_i, cy_hand_i), (0, 165, 255), 2)

        if centroid is not None and depth_mm is not None:
            cx_i, cy_i = int(centroid[0]), int(centroid[1])
            cv2.circle(annotated, (cx_i, cy_i), 8, (255, 255, 255), -1)
            text = (
                f'x: {int(round(centroid[0] - annotated.shape[1] / 2))}, '
                f'y: {int(round(centroid[1] - annotated.shape[0] / 2))}, '
                f'z(mm): {int(round(depth_mm))}'
            )
            cv2.putText(
                annotated,
                text,
                (max(12, cx_i - 140), min(annotated.shape[0] - 12, cy_i + 26)),
                cv2.FONT_HERSHEY_COMPLEX,
                0.5,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )

        cv2.putText(
            annotated,
            f'Gesture: {right_gesture}',
            (20, 32),
            cv2.FONT_HERSHEY_DUPLEX,
            0.7,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )

        self.publisher_gesture.publish(String(data=right_gesture))
        if (
            self._prev_gesture == 'Thumb_Up'
            and right_gesture not in ('Thumb_Up', 'Thumb_Down')
        ):
            self._reset_depth_reference()
            self._reset_waypoint_smoothers()
        self._prev_gesture = right_gesture

        image_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        self.publisher_image.publish(image_msg)
        if self.publisher_legacy_image is not None:
            self.publisher_legacy_image.publish(image_msg)

        if self.show_window:
            cv2.imshow('Dexia Hand Tracker', annotated)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                rclpy.shutdown()

    def destroy_node(self):
        if self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HandTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
