#!/usr/bin/env python3
"""Gesture-to-pickplace trigger for fast hand-tracker integration tests.

Subscribes:
  - /right_gesture (std_msgs/String)
Publishes:
  - /trigger_pick_place (std_msgs/String)
"""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class HandPickPlaceTriggerNode(Node):
    def __init__(self) -> None:
        super().__init__("hand_pick_place_trigger_node")

        self.declare_parameter("trigger_gesture", "Closed_Fist")
        self.declare_parameter("hold_seconds", 1.0)
        self.declare_parameter("cooldown_seconds", 8.0)
        self.declare_parameter("command_on_trigger", "all|any|left")

        self.trigger_gesture = str(self.get_parameter("trigger_gesture").value).strip() or "Closed_Fist"
        self.hold_seconds = max(0.2, float(self.get_parameter("hold_seconds").value))
        self.cooldown_seconds = max(0.0, float(self.get_parameter("cooldown_seconds").value))
        self.command_on_trigger = str(self.get_parameter("command_on_trigger").value).strip() or "all|any|left"

        qos_transient = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.trigger_pub = self.create_publisher(String, "trigger_pick_place", qos_transient)
        self.gesture_sub = self.create_subscription(String, "right_gesture", self.on_gesture, 10)

        self._hold_start: float | None = None
        self._hold_latched = False
        self._last_trigger_time = 0.0
        self._last_gesture = "None"

        self.get_logger().info(
            "Pick&Place trigger prêt: "
            f"maintenir '{self.trigger_gesture}' {self.hold_seconds:.1f}s -> '{self.command_on_trigger}' "
            f"(cooldown {self.cooldown_seconds:.1f}s)."
        )

    def _publish_trigger(self) -> None:
        msg = String()
        msg.data = self.command_on_trigger
        self.trigger_pub.publish(msg)
        self.get_logger().info(f"Trigger Pick&Place envoyé: {msg.data}")

    def on_gesture(self, msg: String) -> None:
        gesture = msg.data.strip() if msg.data else "None"
        if not gesture:
            gesture = "None"

        now = time.monotonic()

        if gesture == self.trigger_gesture:
            if self._hold_start is None:
                self._hold_start = now
                self._hold_latched = False
            elif not self._hold_latched and (now - self._hold_start) >= self.hold_seconds:
                if (now - self._last_trigger_time) >= self.cooldown_seconds:
                    self._publish_trigger()
                    self._last_trigger_time = now
                else:
                    remaining = self.cooldown_seconds - (now - self._last_trigger_time)
                    self.get_logger().debug(f"Cooldown actif ({remaining:.1f}s).")
                self._hold_latched = True
        else:
            self._hold_start = None
            self._hold_latched = False

        self._last_gesture = gesture


def main(args=None):
    rclpy.init(args=args)
    node = HandPickPlaceTriggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()

