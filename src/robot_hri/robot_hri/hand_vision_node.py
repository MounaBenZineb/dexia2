#!/usr/bin/env python3
"""Webcam or ROS camera + MediaPipe → /hand/pose + /hand/gesture (One-Euro + gesture debounce)."""

from __future__ import annotations

import os
import threading
from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from robot_hri.one_euro_filter import OneEuroFilter

try:
    import mediapipe as mp
except ImportError:
    mp = None  # type: ignore

_HAS_MP = mp is not None
_HAS_TASK_API = False
BaseOptions = None  # type: ignore
GestureRecognizer = None  # type: ignore
GestureRecognizerOptions = None  # type: ignore
RunningMode = None  # type: ignore

if _HAS_MP:
    try:
        from mediapipe.tasks.python import BaseOptions
        from mediapipe.tasks.python.vision import (
            GestureRecognizer,
            GestureRecognizerOptions,
            RunningMode,
        )

        _HAS_TASK_API = True
    except ImportError:
        pass


def _workspace_root() -> Path:
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'src' / 'robot_hri').is_dir():
            return parent
    env = os.environ.get('DEXIA_WORKSPACE', '').strip()
    if env:
        return Path(env).expanduser().resolve()
    return Path.home() / 'Desktop' / 'ws_moveit'


def _candidate_model_paths(filename: str) -> List[str]:
    out: List[str] = []
    try:
        from ament_index_python.packages import get_package_share_directory

        share = get_package_share_directory('robot_hri')
        out.append(str(Path(share) / 'models' / filename))
    except Exception:
        pass
    root = _workspace_root()
    out.extend(
        [
            str(root / 'src' / 'robot_hri' / 'models' / filename),
            str(root / 'src' / 'FrankaTeleop-main' / 'handcv' / 'config' / filename),
            str(root / 'src' / 'FrankaTeleop' / 'handcv' / 'config' / filename),
        ]
    )
    return out


def _resolve_model(filename: str) -> Optional[str]:
    for p in _candidate_model_paths(filename):
        if p and os.path.isfile(p):
            return p
    return None


def _normalize_gesture(name: str) -> str:
    clean = name.strip().replace(' ', '_')
    allowed = {'Thumb_Up', 'Thumb_Down', 'Closed_Fist', 'Open_Palm', 'None'}
    return clean if clean in allowed else 'None'


def _find_right_hand_index(handedness_list) -> int:
    if not handedness_list:
        return 0
    for i, h in enumerate(handedness_list):
        if h and h[0].category_name.lower() == 'right':
            return i
    return 0


def _manual_gesture_from_landmarks(hand_lms) -> str:
    def up(tip: int, pip: int) -> bool:
        return hand_lms[tip].y < hand_lms[pip].y

    index_up = up(8, 6)
    middle_up = up(12, 10)
    ring_up = up(16, 14)
    pinky_up = up(20, 18)
    t_tip, t_ip, t_mcp = hand_lms[4], hand_lms[3], hand_lms[2]
    others_folded = not (index_up or middle_up or ring_up or pinky_up)
    all_four = index_up and middle_up and ring_up and pinky_up
    if all_four:
        return 'Closed_Fist'
    thumb_up = t_tip.y < t_ip.y - 0.032 and t_ip.y < t_mcp.y - 0.018
    thumb_down = t_tip.y > t_ip.y + 0.032 and t_ip.y > t_mcp.y + 0.018
    if others_folded and thumb_up:
        return 'Thumb_Up'
    if others_folded and thumb_down:
        return 'Thumb_Down'
    if others_folded:
        return 'Open_Palm'
    return 'None'


def _centroid_lm9(hand_lms, w: int, h: int) -> Tuple[float, float]:
    lm = hand_lms[9]
    return float(lm.x * w), float(lm.y * h)


def _depth_mm(depth_bgr: Optional[np.ndarray], cx: float, cy: float) -> float:
    if depth_bgr is None:
        return 500.0
    ih, iw = depth_bgr.shape[:2]
    ix = int(np.clip(round(cx), 0, max(iw - 1, 0)))
    iy = int(np.clip(round(cy), 0, max(ih - 1, 0)))
    v = float(depth_bgr[iy, ix])
    if not np.isfinite(v) or v <= 0.0:
        return 500.0
    if v < 10.0:
        return v * 1000.0
    return v


class HandVisionNode(Node):
    def __init__(self) -> None:
        super().__init__('hand_vision_node')

        self.declare_parameter('use_ros_camera', False)
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('show_window', True)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('color_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/aligned_depth_to_color/image_raw')
        self.declare_parameter('gesture_model_filename', 'gesture_recognizer.task')
        self.declare_parameter('one_euro_min_cutoff', 1.5)
        self.declare_parameter('one_euro_beta', 0.007)
        self.declare_parameter('gesture_stable_frames', 4)
        self.declare_parameter('pick_place_ui_hints', False)

        self._use_ros = bool(self.get_parameter('use_ros_camera').value)
        self._cam_index = int(self.get_parameter('camera_index').value)
        self._show = bool(self.get_parameter('show_window').value)
        rate = max(5.0, float(self.get_parameter('publish_rate_hz').value))
        self._hints = bool(self.get_parameter('pick_place_ui_hints').value)

        min_c = float(self.get_parameter('one_euro_min_cutoff').value)
        beta = float(self.get_parameter('one_euro_beta').value)
        self._fx = OneEuroFilter(freq=rate, min_cutoff=min_c, beta=beta)
        self._fy = OneEuroFilter(freq=rate, min_cutoff=min_c, beta=beta)
        self._fz = OneEuroFilter(freq=rate, min_cutoff=min_c, beta=beta)

        self._pose_pub = self.create_publisher(PoseStamped, '/hand/pose', 10)
        self._gesture_pub = self.create_publisher(String, '/hand/gesture', 10)
        self._hands_pub = self.create_publisher(Bool, '/hand/detected', 10)

        self._bridge = CvBridge()
        self._cap: Optional[cv2.VideoCapture] = None
        self._ros_bgr: Optional[np.ndarray] = None
        self._ros_depth: Optional[np.ndarray] = None
        self._lock = threading.Lock()

        if self._use_ros:
            ct = str(self.get_parameter('color_topic').value)
            dt = str(self.get_parameter('depth_topic').value)
            self.create_subscription(Image, ct, self._on_color, 10)
            self.create_subscription(Image, dt, self._on_depth, 10)
        else:
            self._cap = cv2.VideoCapture(self._cam_index)
            if not self._cap.isOpened():
                self.get_logger().error(f'Cannot open camera index {self._cam_index}')

        self._gest_task = None
        self._hands_legacy = None
        self._use_tasks = False
        if _HAS_MP:
            gpath = _resolve_model(str(self.get_parameter('gesture_model_filename').value))
            if gpath and _HAS_TASK_API and GestureRecognizer is not None:
                try:
                    opts = GestureRecognizerOptions(
                        base_options=BaseOptions(model_asset_path=gpath),
                        running_mode=RunningMode.IMAGE,
                        num_hands=2,
                    )
                    self._gest_task = GestureRecognizer.create_from_options(opts)
                    self._use_tasks = True
                    self.get_logger().info(f'GestureRecognizer: {gpath}')
                except Exception as ex:
                    self.get_logger().warn(f'GestureRecognizer init failed: {ex}')
            if not self._use_tasks:
                self._hands_legacy = mp.solutions.hands.Hands(
                    max_num_hands=2,
                    model_complexity=1,
                    min_detection_confidence=0.6,
                    min_tracking_confidence=0.5,
                )
                self.get_logger().info('Using MediaPipe legacy Hands + rule-based gestures.')
        else:
            self.get_logger().error('mediapipe not installed.')

        self._stable_need = max(1, int(self.get_parameter('gesture_stable_frames').value))
        self._pending_gesture = 'None'
        self._pending_count = 0
        self._published_gesture = 'None'

        period = 1.0 / rate
        self._timer = self.create_timer(period, self._tick)
        self.get_logger().info(
            f'hand_vision_node ready (ros_cam={self._use_ros}, rate={rate:.1f}Hz, show={self._show})'
        )

    def _on_color(self, msg: Image) -> None:
        try:
            bgr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with self._lock:
                self._ros_bgr = bgr
        except Exception:
            pass

    def _on_depth(self, msg: Image) -> None:
        try:
            d = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            with self._lock:
                self._ros_depth = d.astype(np.float32)
        except Exception:
            pass

    def _read_frame(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        if self._use_ros:
            with self._lock:
                if self._ros_bgr is None:
                    return None, None
                return self._ros_bgr.copy(), None if self._ros_depth is None else self._ros_depth.copy()
        if self._cap is None or not self._cap.isOpened():
            return None, None
        ok, bgr = self._cap.read()
        if not ok:
            return None, None
        bgr = cv2.flip(bgr, 1)
        return bgr, None

    def _process_tasks(self, rgb: np.ndarray, w: int, h: int) -> Tuple[Optional[object], str]:
        assert self._gest_task is not None
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        res = self._gest_task.recognize(mp_image)
        if not res.hand_landmarks:
            return None, 'None'
        idx = _find_right_hand_index(res.handedness)
        if idx >= len(res.hand_landmarks):
            idx = 0
        lms = res.hand_landmarks[idx]
        g = 'None'
        if res.gestures and idx < len(res.gestures) and res.gestures[idx]:
            g = _normalize_gesture(res.gestures[idx][0].category_name)
        return lms, g

    def _process_legacy(self, rgb: np.ndarray, w: int, h: int) -> Tuple[Optional[object], str]:
        assert self._hands_legacy is not None
        res = self._hands_legacy.process(rgb)
        if not res.multi_hand_landmarks:
            return None, 'None'
        idx = _find_right_hand_index(res.multi_handedness)
        if idx >= len(res.multi_hand_landmarks):
            idx = 0
        lms = res.multi_hand_landmarks[idx].landmark
        return lms, _manual_gesture_from_landmarks(lms)

    def _stabilize_gesture(self, raw: str) -> str:
        if raw == self._pending_gesture:
            self._pending_count += 1
        else:
            self._pending_gesture = raw
            self._pending_count = 1
        if self._pending_gesture != self._published_gesture and self._pending_count >= self._stable_need:
            self._published_gesture = self._pending_gesture
        return self._published_gesture

    def _tick(self) -> None:
        if not _HAS_MP or (self._gest_task is None and self._hands_legacy is None):
            return

        bgr, depth = self._read_frame()
        if bgr is None:
            return

        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

        lms = None
        g_raw = 'None'
        try:
            if self._use_tasks and self._gest_task is not None:
                lms, g_raw = self._process_tasks(rgb, w, h)
            elif self._hands_legacy is not None:
                lms, g_raw = self._process_legacy(rgb, w, h)
        except Exception as ex:
            self.get_logger().warn(f'MediaPipe: {ex}')
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if lms is None:
            self._hands_pub.publish(Bool(data=False))
            prev = self._published_gesture
            out_g = self._stabilize_gesture('None')
            if out_g != prev:
                self._gesture_pub.publish(String(data=out_g))
            return

        self._hands_pub.publish(Bool(data=True))
        cx, cy = _centroid_lm9(lms, w, h)
        dz = _depth_mm(depth, cx, cy)
        fx = self._fx(cx, now)
        fy = self._fy(cy, now)
        fz = self._fz(dz, now)

        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'camera_rgb_optical_frame'
        ps.pose.position.x = float(fx)
        ps.pose.position.y = float(fy)
        ps.pose.position.z = float(fz)
        self._pose_pub.publish(ps)

        prev = self._published_gesture
        out_g = self._stabilize_gesture(g_raw)
        if out_g != prev:
            self._gesture_pub.publish(String(data=out_g))

        if self._show:
            vis = bgr.copy()
            for lm in lms:
                px, py = int(lm.x * w), int(lm.y * h)
                cv2.circle(vis, (px, py), 2, (0, 255, 0), -1)
            cv2.putText(
                vis,
                f'{self._published_gesture} z={fz:.0f}mm',
                (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
            )
            if self._hints:
                cv2.putText(
                    vis,
                    'Thumb up: pause | Release: track | Thumb down: quit',
                    (10, h - 16),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (200, 200, 255),
                    1,
                )
            cv2.imshow('Dexia hand vision', vis)
            cv2.waitKey(1)

    def destroy_node(self) -> bool:
        if self._cap is not None:
            self._cap.release()
        if self._hands_legacy is not None:
            self._hands_legacy.close()
        if self._show:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = HandVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
