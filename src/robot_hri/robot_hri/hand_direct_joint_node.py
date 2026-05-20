#!/usr/bin/env python3
"""Direct angular teleop: maps hand position to joint angles without IK.

Maps hand displacement from the image center directly to joint angles.
No inverse kinematics needed — pure angular mapping.

Joint mapping (6 DOF à partir du waypoint image + profondeur) :
  - joint_1 : déplacement horizontal (base)
  - joint_2 : déplacement vertical (épaule)
  - joint_3 : variation de profondeur z (mm) par rapport à une référence
  - joint_4 : orientation dans le plan image atan2(dy, dx)
  - joint_5 : inclinaison main avant/arrière (pitch) ou diagonal
  - joint_6 : inclinaison main gauche/droite (roll) ou autres modes (params)

Gestures:
  - Closed_Fist  → close gripper
  - Open_Palm    → open gripper
  - Thumb_Up     → pause tracking (release to resume)
  - Thumb_Down   → stop tracking + optional shutdown

Subscribes:
  /waypoint       (PoseStamped) — hand centroid in pixels from hand_teleop_node
  /right_gesture  (String)      — gesture label from hand_teleop_node

Publishes:
  /dexia/command/joints   (JointState) — direct joint angle commands
  /dexia/command/gripper  (String)     — open / close gripper
"""

from __future__ import annotations

import math
import time
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class HandDirectJointNode(Node):
    """Map hand position (x, y, z) and in-plane pose to six arm joint angles."""

    def __init__(self) -> None:
        super().__init__('hand_direct_joint_node')

        # ── Parameters ──────────────────────────────────────────────
        # Image dimensions (must match the camera resolution)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)

        # Pixels of displacement from center that correspond to full ±90°.
        # Smaller value = more sensitive.  Larger = needs bigger hand movement.
        self.declare_parameter('half_range_px', 180.0)

        # Maximum joint angle in radians (π/2 = 90° → 180° total range)
        self.declare_parameter('max_joint_angle_rad', math.pi / 2.0)

        # Joint names for the arm
        self.declare_parameter(
            'arm_joint_names',
            ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
        )

        # Neutral (initial) angle for each joint in radians
        self.declare_parameter(
            'neutral_joint_angles', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        )

        # Command topics (must agree with moveit_bridge_node)
        self.declare_parameter('joint_command_topic', '/dexia/command/joints')
        self.declare_parameter('gripper_command_topic', '/dexia/command/gripper')

        # Smoothing (low-pass filter coefficient: 0 = frozen, 1 = instant)
        self.declare_parameter('lpf_alpha', 0.18)
        self.declare_parameter('adaptive_smoothing', True)
        self.declare_parameter('adaptive_alpha_min', 0.18)
        self.declare_parameter('adaptive_alpha_max', 0.30)
        # Main immobile : geler les angles après N frames stables
        self.declare_parameter('hold_stable_threshold_rad', 0.02)
        self.declare_parameter('hold_stable_frames', 5)
        self.declare_parameter('hold_alpha', 0.02)
        # Limite vitesse articulations (rad/tick) — anti-tremblement servos
        self.declare_parameter('max_joint_step_rad', 0.0)

        # Publishing rate
        self.declare_parameter('publish_rate_hz', 25.0)

        # Dead-zone ratio (0–1). Inside dead-zone, angle is 0.
        self.declare_parameter('deadzone_ratio', 0.10)
        self.declare_parameter('tilt_deadzone_ratio', 0.10)
        self.declare_parameter('joint4_deadzone_ratio', 0.05)
        self.declare_parameter('joint4_center_radius_px', 15.0)

        # Axis inversion (depends on camera/robot orientation)
        self.declare_parameter('invert_x', False)
        self.declare_parameter('invert_y', True)   # pixel Y is inverted vs. "up"

        # Gesture behaviour
        self.declare_parameter('auto_start', True)
        self.declare_parameter('shutdown_on_thumb_down', True)

        # Per-joint gains (1.0 = nominal)
        self.declare_parameter('joint1_gain', 1.15)
        self.declare_parameter('joint2_gain', 1.15)
        self.declare_parameter('joint4_gain', 1.0)
        # Profondeur (mm) -> joint_3 : main proche = bras en avant (signe URDF)
        self.declare_parameter('depth_half_range_mm', 50.0)
        self.declare_parameter('depth_valid_min_mm', 1.0)
        # True : main proche -> angle négatif (avant), main loin -> angle positif (arrière)
        self.declare_parameter('invert_depth', True)
        self.declare_parameter('joint3_approach_gain', 1.0)
        self.declare_parameter('joint3_recede_gain', 1.45)
        self.declare_parameter('depth_deadzone_ratio', 0.06)
        # Amplitude relative pour joints 5–6 seulement
        self.declare_parameter('aux_joint_scale', 0.82)
        self.declare_parameter('diag_deadzone_ratio', 0.04)
        # Diagonal intent extraction for joints 5/6:
        # require a minimum radius so pure horizontal/vertical motion does not excite diagonals.
        self.declare_parameter('diag_min_radius_ratio', 0.10)
        # joint_5 : pitch (avant/arrière) | diagonal
        self.declare_parameter('joint5_source', 'pitch')
        self.declare_parameter('joint5_gain', 1.2)
        self.declare_parameter('pitch_half_range_rad', 0.75)
        self.declare_parameter('invert_pitch', False)
        # joint_6 : roll (gauche/droite) | spread | horizontal | diagonal
        self.declare_parameter('joint6_source', 'roll')
        self.declare_parameter('joint6_gain', 1.2)
        self.declare_parameter('roll_half_range_rad', 0.85)
        self.declare_parameter('spread_half_range', 0.22)
        self.declare_parameter('invert_roll', False)
        self.declare_parameter('invert_spread', False)

        # ── Read parameters ─────────────────────────────────────────
        self.image_width = int(self.get_parameter('image_width').value)
        self.image_height = int(self.get_parameter('image_height').value)
        self.half_range_px = max(1.0, float(self.get_parameter('half_range_px').value))
        self.max_angle = float(self.get_parameter('max_joint_angle_rad').value)
        self.arm_joint_names = [
            str(v) for v in self.get_parameter('arm_joint_names').value
        ]
        neutral = [float(v) for v in self.get_parameter('neutral_joint_angles').value]
        while len(neutral) < len(self.arm_joint_names):
            neutral.append(0.0)
        self.neutral_angles = neutral

        self.joint_command_topic = str(self.get_parameter('joint_command_topic').value)
        self.gripper_command_topic = str(self.get_parameter('gripper_command_topic').value)
        self.lpf_alpha = max(0.0, min(1.0, float(self.get_parameter('lpf_alpha').value)))
        self.adaptive_smoothing = bool(self.get_parameter('adaptive_smoothing').value)
        self.adaptive_alpha_min = max(
            0.0, min(1.0, float(self.get_parameter('adaptive_alpha_min').value))
        )
        self.adaptive_alpha_max = max(
            0.0, min(1.0, float(self.get_parameter('adaptive_alpha_max').value))
        )
        if self.adaptive_alpha_max < self.adaptive_alpha_min:
            self.adaptive_alpha_min, self.adaptive_alpha_max = (
                self.adaptive_alpha_max,
                self.adaptive_alpha_min,
            )
        self.publish_rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.max_joint_step_rad = max(
            0.0, float(self.get_parameter('max_joint_step_rad').value)
        )
        self.deadzone = max(0.0, min(0.5, float(self.get_parameter('deadzone_ratio').value)))
        self.tilt_deadzone = max(
            0.0, min(0.4, float(self.get_parameter('tilt_deadzone_ratio').value))
        )
        self.joint4_deadzone = max(
            0.0, min(0.4, float(self.get_parameter('joint4_deadzone_ratio').value))
        )
        self.joint4_center_radius_px = max(
            1.0, float(self.get_parameter('joint4_center_radius_px').value)
        )
        self.hold_stable_threshold = max(
            0.005, float(self.get_parameter('hold_stable_threshold_rad').value)
        )
        self.hold_stable_frames = max(1, int(self.get_parameter('hold_stable_frames').value))
        self.hold_alpha = max(
            0.01, min(0.5, float(self.get_parameter('hold_alpha').value))
        )
        self.invert_x = bool(self.get_parameter('invert_x').value)
        self.invert_y = bool(self.get_parameter('invert_y').value)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.shutdown_on_thumb_down = bool(self.get_parameter('shutdown_on_thumb_down').value)

        self.depth_half_range_mm = max(20.0, float(self.get_parameter('depth_half_range_mm').value))
        self.depth_valid_min_mm = max(0.0, float(self.get_parameter('depth_valid_min_mm').value))
        self.invert_depth = bool(self.get_parameter('invert_depth').value)
        self.joint3_approach_gain = max(
            0.5, min(2.5, float(self.get_parameter('joint3_approach_gain').value))
        )
        self.joint3_recede_gain = max(
            0.5, min(2.5, float(self.get_parameter('joint3_recede_gain').value))
        )
        self.joint1_gain = max(0.5, min(2.0, float(self.get_parameter('joint1_gain').value)))
        self.joint2_gain = max(0.5, min(2.0, float(self.get_parameter('joint2_gain').value)))
        self.joint4_gain = max(0.5, min(2.0, float(self.get_parameter('joint4_gain').value)))
        self.aux_joint_scale = max(0.1, min(1.0, float(self.get_parameter('aux_joint_scale').value)))
        self.depth_deadzone = max(
            0.0, min(0.4, float(self.get_parameter('depth_deadzone_ratio').value))
        )
        self.diag_deadzone = max(
            0.0, min(0.4, float(self.get_parameter('diag_deadzone_ratio').value))
        )
        self.diag_min_radius_ratio = max(
            0.0, min(0.8, float(self.get_parameter('diag_min_radius_ratio').value))
        )
        self.joint5_source = str(self.get_parameter('joint5_source').value).strip().lower()
        self.joint5_gain = max(0.5, min(2.5, float(self.get_parameter('joint5_gain').value)))
        self.pitch_half_range_rad = max(
            0.2, min(2.0, float(self.get_parameter('pitch_half_range_rad').value))
        )
        self.invert_pitch = bool(self.get_parameter('invert_pitch').value)
        self.joint6_source = str(self.get_parameter('joint6_source').value).strip().lower()
        self.joint6_gain = max(0.5, min(2.5, float(self.get_parameter('joint6_gain').value)))
        self.roll_half_range_rad = max(
            0.2, min(2.0, float(self.get_parameter('roll_half_range_rad').value))
        )
        self.spread_half_range = max(
            0.05, min(0.6, float(self.get_parameter('spread_half_range').value))
        )
        self.invert_roll = bool(self.get_parameter('invert_roll').value)
        self.invert_spread = bool(self.get_parameter('invert_spread').value)

        # ── Image center = reference / initial state ────────────────
        self.center_x = self.image_width / 2.0
        self.center_y = self.image_height / 2.0

        # ── State ───────────────────────────────────────────────────
        self.tracking_active = self.auto_start
        self.prev_gesture = 'None'
        self.last_gripper_cmd = 'open'
        self.current_angles = list(self.neutral_angles)
        self.target_angles = list(self.neutral_angles)
        self.latest_waypoint: Optional[np.ndarray] = None
        self.depth_ref_mm: Optional[float] = None
        self.pitch_ref_rad: Optional[float] = None
        self.roll_ref_rad: Optional[float] = None
        self.spread_ref: Optional[float] = None
        self.latest_pitch_rad = 0.0
        self.latest_roll_rad = 0.0
        self.latest_spread = 0.0
        self._last_plane_ratio = 0.0
        self._stable_frame_count = 0
        self.last_log_time = 0.0

        # ── Publishers ──────────────────────────────────────────────
        self.joint_pub = self.create_publisher(
            JointState, self.joint_command_topic, 10
        )
        self.gripper_pub = self.create_publisher(
            String, self.gripper_command_topic, 10
        )

        # ── Subscribers ─────────────────────────────────────────────
        self.create_subscription(PoseStamped, 'waypoint', self._waypoint_cb, 10)
        self.create_subscription(String, 'right_gesture', self._gesture_cb, 10)

        # ── Timer ───────────────────────────────────────────────────
        period = 1.0 / self.publish_rate_hz
        self.create_timer(period, self._timer_cb)

        # Initial gripper open
        self.gripper_pub.publish(String(data='open'))

        self.get_logger().info(
            f'Direct joint teleop (6-DOF) | center=({self.center_x:.0f}, {self.center_y:.0f}), '
            f'half_range={self.half_range_px:.0f}px, max_angle=±{math.degrees(self.max_angle):.0f}°, '
            f'depth_range={self.depth_half_range_mm:.0f}mm (j3: proche=avant, invert_depth={self.invert_depth}), '
            f'j1g={self.joint1_gain:.2f}, j2g={self.joint2_gain:.2f}, j4g={self.joint4_gain:.2f}, '
            f'j5={self.joint5_source} (avant/arrière), j6={self.joint6_source} (gauche/droite)'
        )

    # ── Callbacks ───────────────────────────────────────────────────

    def _waypoint_cb(self, msg: PoseStamped) -> None:
        """Receive hand centroid + roll/spread in orientation (hand_teleop_node)."""
        self.latest_waypoint = np.array(
            [
                float(msg.pose.position.x),
                float(msg.pose.position.y),
                float(msg.pose.position.z),
            ],
            dtype=float,
        )
        self.latest_pitch_rad = float(msg.pose.orientation.x)
        self.latest_roll_rad = float(msg.pose.orientation.z)
        self.latest_spread = float(msg.pose.orientation.y)

    def _gesture_cb(self, msg: String) -> None:
        """Handle gestures for gripper + tracking control."""
        gesture = msg.data.strip() if msg.data else 'None'

        # Gripper
        if gesture == 'Closed_Fist':
            self._set_gripper('close')
        elif gesture == 'Open_Palm':
            self._set_gripper('open')

        # Tracking pause / stop
        if gesture == 'Thumb_Up':
            if self.tracking_active:
                self.get_logger().info('Thumb_Up: tracking paused.')
            self.tracking_active = False
        elif gesture == 'Thumb_Down':
            self.tracking_active = False
            self.get_logger().warn('Thumb_Down: tracking stopped.')
            if self.shutdown_on_thumb_down:
                self.get_logger().warn('Shutdown requested by gesture.')
                rclpy.shutdown()
                return

        # Resume after Thumb_Up release
        if (
            self.prev_gesture == 'Thumb_Up'
            and gesture not in ('Thumb_Up', 'Thumb_Down')
        ):
            self.tracking_active = True
            self.depth_ref_mm = None
            self.pitch_ref_rad = None
            self.roll_ref_rad = None
            self.spread_ref = None
            self._stable_frame_count = 0
            self.get_logger().info('Tracking resumed (depth/pitch/roll recalibrated).')

        self.prev_gesture = gesture

    def _set_gripper(self, cmd: str) -> None:
        if cmd != self.last_gripper_cmd:
            self.gripper_pub.publish(String(data=cmd))
            self.last_gripper_cmd = cmd
            self.get_logger().info(f'Gripper → {cmd}')

    # ── Joint mapping ───────────────────────────────────────────────

    def _apply_deadzone(self, ratio: float) -> float:
        """Remove small jitter near center."""
        if abs(ratio) < self.deadzone:
            return 0.0
        # Rescale so that edge of dead-zone starts at 0
        sign = 1.0 if ratio >= 0.0 else -1.0
        return sign * (abs(ratio) - self.deadzone) / (1.0 - self.deadzone)

    def _apply_deadzone_custom(self, ratio: float, dz: float) -> float:
        if abs(ratio) < dz:
            return 0.0
        sign = 1.0 if ratio >= 0.0 else -1.0
        return sign * (abs(ratio) - dz) / (1.0 - dz)

    def _ratio_from_delta(self, delta: float, half_range: float, invert: bool) -> float:
        if half_range <= 1e-6:
            return 0.0
        ratio = float(np.clip(delta / half_range, -1.0, 1.0))
        if invert:
            ratio = -ratio
        return self._apply_deadzone_custom(ratio, self.tilt_deadzone)

    def _wrap_angle_delta(self, delta: float) -> float:
        while delta > math.pi:
            delta -= 2.0 * math.pi
        while delta < -math.pi:
            delta += 2.0 * math.pi
        return delta

    def _compute_joint5_ratio(
        self, ratio_x: float, ratio_y: float, ratio_sum: float
    ) -> float:
        src = self.joint5_source
        if src == 'pitch':
            if self.pitch_ref_rad is None:
                self.pitch_ref_rad = self.latest_pitch_rad
            delta = self._wrap_angle_delta(self.latest_pitch_rad - self.pitch_ref_rad)
            return self._ratio_from_delta(delta, self.pitch_half_range_rad, self.invert_pitch)
        if src == 'vertical':
            return float(np.clip(ratio_y, -1.0, 1.0))
        return ratio_sum

    def _compute_joint6_ratio(
        self, ratio_x: float, ratio_y: float, ratio_diff: float
    ) -> float:
        src = self.joint6_source
        if src == 'horizontal':
            return float(np.clip(ratio_x, -1.0, 1.0))
        if src == 'spread':
            if self.spread_ref is None:
                self.spread_ref = self.latest_spread
            delta = self.latest_spread - self.spread_ref
            return self._ratio_from_delta(delta, self.spread_half_range, self.invert_spread)
        if src == 'roll':
            if self.roll_ref_rad is None:
                self.roll_ref_rad = self.latest_roll_rad
            delta = self._wrap_angle_delta(self.latest_roll_rad - self.roll_ref_rad)
            return self._ratio_from_delta(delta, self.roll_half_range_rad, self.invert_roll)
        return ratio_diff

    def _compute_target_angles(self) -> None:
        """Map hand X/Y/Z to six joint angles (direct heuristic teleop)."""
        if self.latest_waypoint is None or not self.tracking_active:
            return

        # Displacement from image center (pixels)
        dx = float(self.latest_waypoint[0] - self.center_x)
        dy = float(self.latest_waypoint[1] - self.center_y)
        z_mm = float(self.latest_waypoint[2])

        if self.invert_x:
            dx = -dx
        if self.invert_y:
            dy = -dy

        # Normalize to [-1, 1]
        ratio_x = float(np.clip(dx / self.half_range_px, -1.0, 1.0))
        ratio_y = float(np.clip(dy / self.half_range_px, -1.0, 1.0))

        # Apply dead-zone
        ratio_x = self._apply_deadzone(ratio_x)
        ratio_y = self._apply_deadzone(ratio_y)

        # Profondeur -> joint_3 : proche = avant (négatif), loin = arrière (positif)
        ratio_z = 0.0
        if z_mm >= self.depth_valid_min_mm:
            if self.depth_ref_mm is None:
                self.depth_ref_mm = z_mm
            proximity = (z_mm - self.depth_ref_mm) / self.depth_half_range_mm
            if self.invert_depth:
                proximity = -proximity
            ratio_z = float(np.clip(proximity, -1.0, 1.0))
            ratio_z = self._apply_deadzone_custom(ratio_z, self.depth_deadzone)
            if ratio_z < 0.0:
                ratio_z = float(
                    np.clip(ratio_z * self.joint3_approach_gain, -1.0, 0.0)
                )
            elif ratio_z > 0.0:
                ratio_z = float(
                    np.clip(ratio_z * self.joint3_recede_gain, 0.0, 1.0)
                )

        # Orientation dans le plan image -> joint_4 (éviter sauts atan2 près du centre)
        r_px = math.hypot(dx, dy)
        if r_px >= self.joint4_center_radius_px:
            plane = math.atan2(dy, dx) / math.pi
            plane = float(np.clip(plane, -1.0, 1.0))
            plane = self._apply_deadzone_custom(plane, self.joint4_deadzone)
            self._last_plane_ratio = plane
        else:
            plane = self._last_plane_ratio

        # Axes diagonaux orthogonaux → joint_5, joint_6.
        # Use diagonal intent: only when hand radius is large enough and mainly diagonal.
        r = math.hypot(ratio_x, ratio_y)
        ratio_sum = 0.0
        ratio_diff = 0.0
        if r > self.diag_min_radius_ratio:
            # normalized diagonal components
            inv_sqrt2 = 1.0 / math.sqrt(2.0)
            raw_sum = float(np.clip((ratio_x + ratio_y) * inv_sqrt2, -1.0, 1.0))
            raw_diff = float(np.clip((ratio_x - ratio_y) * inv_sqrt2, -1.0, 1.0))
            # attenuate when movement is not strongly diagonal, but keep a base gain
            diag_gain = float(np.clip((r - self.diag_min_radius_ratio) / (1.0 - self.diag_min_radius_ratio), 0.0, 1.0))
            diag_gain = 0.35 + 0.65 * diag_gain
            ratio_sum = self._apply_deadzone_custom(raw_sum, self.diag_deadzone) * diag_gain
            ratio_diff = self._apply_deadzone_custom(raw_diff, self.diag_deadzone) * diag_gain

        aux = self.max_angle * self.aux_joint_scale
        self.target_angles = list(self.neutral_angles)
        self.target_angles[0] = float(
            np.clip(ratio_x * self.max_angle * self.joint1_gain, -self.max_angle, self.max_angle)
        )
        self.target_angles[1] = float(
            np.clip(ratio_y * self.max_angle * self.joint2_gain, -self.max_angle, self.max_angle)
        )
        # joint_3 : amplitude complète ±90° selon distance main
        self.target_angles[2] = float(np.clip(ratio_z * self.max_angle, -self.max_angle, self.max_angle))
        self.target_angles[3] = float(
            np.clip(plane * self.max_angle * self.joint4_gain, -self.max_angle, self.max_angle)
        )
        ratio_j5 = self._compute_joint5_ratio(ratio_x, ratio_y, ratio_sum)
        self.target_angles[4] = float(
            np.clip(ratio_j5 * aux * self.joint5_gain, -self.max_angle, self.max_angle)
        )
        ratio_j6 = self._compute_joint6_ratio(ratio_x, ratio_y, ratio_diff)
        self.target_angles[5] = float(
            np.clip(ratio_j6 * aux * self.joint6_gain, -self.max_angle, self.max_angle)
        )

    # ── Timer publish ───────────────────────────────────────────────

    def _timer_cb(self) -> None:
        """Smooth-filter target angles and publish joint command."""
        self._compute_target_angles()

        # Adaptive low-pass filter:
        # - near target: lower alpha (stable, less jitter)
        # - large hand displacement: higher alpha (more reactive)
        max_delta = 0.0
        for cur, tgt in zip(self.current_angles, self.target_angles):
            max_delta = max(max_delta, abs(tgt - cur))

        if max_delta < self.hold_stable_threshold:
            self._stable_frame_count += 1
        else:
            self._stable_frame_count = 0

        if self.adaptive_smoothing:
            ratio = float(np.clip(max_delta / max(self.max_angle, 1e-6), 0.0, 1.0))
            alpha = self.adaptive_alpha_min + ratio * (
                self.adaptive_alpha_max - self.adaptive_alpha_min
            )
        else:
            alpha = self.lpf_alpha

        if self._stable_frame_count >= self.hold_stable_frames:
            alpha = self.hold_alpha
        for i in range(len(self.current_angles)):
            cur = self.current_angles[i]
            tgt = self.target_angles[i]
            new_val = alpha * tgt + (1.0 - alpha) * cur
            if self.max_joint_step_rad > 0.0:
                delta = new_val - cur
                if abs(delta) > self.max_joint_step_rad:
                    new_val = cur + math.copysign(self.max_joint_step_rad, delta)
            self.current_angles[i] = new_val

        # Publish JointState
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self.arm_joint_names)
        cmd.position = [float(a) for a in self.current_angles]
        self.joint_pub.publish(cmd)

        # Periodic log
        now = time.time()
        if now - self.last_log_time > 3.0 and self.tracking_active:
            j1_deg = math.degrees(self.current_angles[0])
            j2_deg = math.degrees(self.current_angles[1])
            j3_deg = math.degrees(self.current_angles[2])
            j4_deg = math.degrees(self.current_angles[3])
            z_mm = float(self.latest_waypoint[2]) if self.latest_waypoint is not None else 0.0
            self.get_logger().info(
                f'Joints → j1={j1_deg:+6.1f}° j2={j2_deg:+6.1f}° j3={j3_deg:+6.1f}° (z={z_mm:.0f}mm) '
                f'j4={j4_deg:+6.1f}° | gripper={self.last_gripper_cmd}'
            )
            self.last_log_time = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HandDirectJointNode()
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
