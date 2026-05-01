#!/usr/bin/env python3
"""Bridge between hand tracker outputs and robot motion commands.

Subscribes:
  - /waypoint (PoseStamped)
  - /right_gesture (String)
Publishes:
  - /target_hand_pose (PoseStamped)
  - /gripper_command (String)
"""

from __future__ import annotations

from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String


class HandBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('hand_bridge_node')

        self.declare_parameter('x_limits', [0.30, 0.41])
        self.declare_parameter('y_limits', [-0.12, 0.12])
        self.declare_parameter('z_limits', [0.20, 0.30])
        self.declare_parameter('initial_pose', [0.35, 0.0, 0.25])

        self.declare_parameter('xy_scale', 0.0007)      # meters per image pixel
        self.declare_parameter('depth_scale', 0.0007)   # meters per millimeter
        self.declare_parameter('lpf_alpha', 0.22)
        self.declare_parameter('max_step_m', 0.008)
        self.declare_parameter('mapping_mode', 'normalized')
        self.declare_parameter('delta_x_full_range_px', 180.0)
        self.declare_parameter('delta_y_full_range_px', 180.0)
        self.declare_parameter('delta_depth_full_range_mm', 140.0)
        self.declare_parameter('ratio_deadzone', 0.03)

        self.declare_parameter('lower_distance_threshold', 1.0)
        self.declare_parameter('upper_distance_threshold', 150.0)

        self.declare_parameter('publish_rate_hz', 25.0)
        self.declare_parameter('pose_frame_id', 'world')
        self.declare_parameter('shutdown_on_thumb_down', True)
        self.declare_parameter('stop_on_thumb_down', True)
        self.declare_parameter('auto_start_tracking', False)
        self.declare_parameter('resume_on_open_palm', False)

        self.x_limits = self._read_limits('x_limits', [0.2, 0.5])
        self.y_limits = self._read_limits('y_limits', [-0.25, 0.25])
        self.z_limits = self._read_limits('z_limits', [0.1, 0.5])

        init_pose = self._read_limits('initial_pose', [0.35, 0.0, 0.25])
        self.initial_pose = np.array(init_pose, dtype=float)

        self.xy_scale = float(self.get_parameter('xy_scale').value)
        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.lpf_alpha = float(self.get_parameter('lpf_alpha').value)
        self.lpf_alpha = min(1.0, max(0.0, self.lpf_alpha))
        self.max_step_m = max(0.001, float(self.get_parameter('max_step_m').value))
        self.mapping_mode = str(self.get_parameter('mapping_mode').value).strip().lower()
        self.delta_x_full_range_px = max(
            1.0, float(self.get_parameter('delta_x_full_range_px').value)
        )
        self.delta_y_full_range_px = max(
            1.0, float(self.get_parameter('delta_y_full_range_px').value)
        )
        self.delta_depth_full_range_mm = max(
            1.0, float(self.get_parameter('delta_depth_full_range_mm').value)
        )
        self.ratio_deadzone = max(0.0, min(0.2, float(self.get_parameter('ratio_deadzone').value)))

        self.lower_distance_threshold = float(self.get_parameter('lower_distance_threshold').value)
        self.upper_distance_threshold = float(self.get_parameter('upper_distance_threshold').value)

        publish_rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self.pose_frame_id = str(self.get_parameter('pose_frame_id').value)
        self.shutdown_on_thumb_down = bool(self.get_parameter('shutdown_on_thumb_down').value)
        self.stop_on_thumb_down = bool(self.get_parameter('stop_on_thumb_down').value)
        self.auto_start_tracking = bool(self.get_parameter('auto_start_tracking').value)
        self.resume_on_open_palm = bool(self.get_parameter('resume_on_open_palm').value)

        self.pose_publisher = self.create_publisher(PoseStamped, 'target_hand_pose', 10)
        self.gripper_publisher = self.create_publisher(String, 'gripper_command', 10)

        self.create_subscription(PoseStamped, 'waypoint', self.waypoint_callback, 10)
        self.create_subscription(String, 'right_gesture', self.right_gesture_callback, 10)

        self.current_waypoint: Optional[np.ndarray] = None
        self.offset_waypoint: Optional[np.ndarray] = None

        self.move_robot = False
        self.prev_gesture = 'None'

        self.last_published_pose = self.initial_pose.copy()
        self.desired_pose = self.initial_pose.copy()

        self.last_gripper_command = 'open'
        self.gripper_publisher.publish(String(data='open'))

        self.create_timer(1.0 / publish_rate_hz, self.timer_callback)

        self.get_logger().info(
            'Hand bridge ready. Controls: Thumb_Up hold=pause + release=track, '
            'Closed_Fist=close gripper, Open_Palm=open gripper, '
            f'Thumb_Down=stop{" + shutdown" if self.shutdown_on_thumb_down else ""}.'
        )

    def _read_limits(self, key: str, fallback) -> np.ndarray:
        values = self.get_parameter(key).value
        if not isinstance(values, (list, tuple)) or len(values) != 2 and key != 'initial_pose':
            return np.array(fallback, dtype=float)
        if key == 'initial_pose' and (not isinstance(values, (list, tuple)) or len(values) != 3):
            return np.array(fallback, dtype=float)
        return np.array([float(v) for v in values], dtype=float)

    def waypoint_callback(self, msg: PoseStamped) -> None:
        new_waypoint = np.array(
            [
                float(msg.pose.position.x),
                float(msg.pose.position.y),
                float(msg.pose.position.z),
            ],
            dtype=float,
        )

        if self.current_waypoint is not None:
            distance = np.linalg.norm(new_waypoint - self.current_waypoint)
            if distance < self.lower_distance_threshold or distance > self.upper_distance_threshold:
                return

        self.current_waypoint = new_waypoint
        if self.auto_start_tracking and self.offset_waypoint is None:
            self._enable_tracking('First hand waypoint received: tracking enabled.')

    def _enable_tracking(self, reason: str) -> None:
        if self.current_waypoint is None:
            return

        self.move_robot = True
        self.offset_waypoint = self.current_waypoint.copy()
        self.initial_pose = self.last_published_pose.copy()
        self.get_logger().info(reason)

    def _publish_gripper(self, command: str) -> None:
        if command == self.last_gripper_command:
            return
        self.gripper_publisher.publish(String(data=command))
        self.last_gripper_command = command

    def right_gesture_callback(self, msg: String) -> None:
        gesture = msg.data.strip() if msg.data else 'None'
        if not gesture:
            gesture = 'None'

        if gesture == 'Thumb_Up':
            self.move_robot = False
        elif gesture == 'Thumb_Down' and self.stop_on_thumb_down:
            self.move_robot = False

        if gesture == 'Closed_Fist':
            self._publish_gripper('close')
        elif gesture == 'Open_Palm':
            self._publish_gripper('open')

        if (
            self.prev_gesture == 'Thumb_Up'
            and gesture not in {'Thumb_Up', 'Thumb_Down'}
        ):
            self._enable_tracking('Tracking resumed from current hand position.')

        if (
            self.resume_on_open_palm
            and gesture == 'Open_Palm'
            and not self.move_robot
        ):
            self._enable_tracking('Open_Palm detected: tracking enabled.')

        if gesture == 'Thumb_Down':
            if self.prev_gesture != 'Thumb_Down':
                if self.stop_on_thumb_down:
                    self.get_logger().warn('Thumb_Down received: tracking stopped.')
                else:
                    self.get_logger().warn('Thumb_Down detected (ignored by config).')
            if self.shutdown_on_thumb_down:
                self.get_logger().warn('Shutdown requested by gesture.')
                rclpy.shutdown()

        self.prev_gesture = gesture

    def _clamp_target(self, target: np.ndarray) -> np.ndarray:
        target[0] = float(np.clip(target[0], self.x_limits[0], self.x_limits[1]))
        target[1] = float(np.clip(target[1], self.y_limits[0], self.y_limits[1]))
        target[2] = float(np.clip(target[2], self.z_limits[0], self.z_limits[1]))
        return target

    def _centered_axis_map(self, ratio: float, center: float, low: float, high: float) -> float:
        ratio = float(np.clip(ratio, -1.0, 1.0))
        if abs(ratio) < self.ratio_deadzone:
            return float(center)
        ratio_sign = 1.0 if ratio >= 0.0 else -1.0
        span = (high - center) if ratio_sign > 0.0 else (center - low)
        return float(center + ratio * span)

    def timer_callback(self) -> None:
        if not self.move_robot or self.current_waypoint is None or self.offset_waypoint is None:
            return

        delta = self.current_waypoint - self.offset_waypoint

        target = self.initial_pose.copy()
        if self.mapping_mode == 'normalized':
            # Use the full robot workspace with intuitive hand motion:
            # X <- depth, Y <- image x, Z <- -image y.
            rx = float(np.clip(delta[0] / self.delta_x_full_range_px, -1.0, 1.0))
            ry = float(np.clip(delta[1] / self.delta_y_full_range_px, -1.0, 1.0))
            rz = float(np.clip(delta[2] / self.delta_depth_full_range_mm, -1.0, 1.0))
            target[0] = self._centered_axis_map(
                rz, target[0], self.x_limits[0], self.x_limits[1]
            )
            target[1] = self._centered_axis_map(
                -rx, target[1], self.y_limits[0], self.y_limits[1]
            )
            target[2] = self._centered_axis_map(
                -ry, target[2], self.z_limits[0], self.z_limits[1]
            )
        else:
            # Legacy linear delta mapping.
            target[0] = target[0] + delta[2] * self.depth_scale
            target[1] = target[1] - delta[0] * self.xy_scale
            target[2] = target[2] - delta[1] * self.xy_scale
        target = self._clamp_target(target)

        # Limit per-cycle spatial jump to keep planning stable.
        step = target - self.last_published_pose
        step_norm = float(np.linalg.norm(step))
        if step_norm > self.max_step_m:
            target = self.last_published_pose + (step / step_norm) * self.max_step_m

        filtered = self.lpf_alpha * target + (1.0 - self.lpf_alpha) * self.last_published_pose
        self.desired_pose = filtered
        self.last_published_pose = filtered

        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.pose_frame_id
        pose.pose.position.x = float(filtered[0])
        pose.pose.position.y = float(filtered[1])
        pose.pose.position.z = float(filtered[2])

        # Keep gripper oriented downward like in the reference teleop flow.
        pose.pose.orientation.x = 1.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 0.0

        self.pose_publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = HandBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
