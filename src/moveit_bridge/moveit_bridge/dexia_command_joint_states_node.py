#!/usr/bin/env python3
"""Simulation: /dexia/command/joints (+ gripper string) -> /joint_states for RViz + RSP."""

from __future__ import annotations

import threading
from typing import Dict, List

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class DexiaCommandJointStatesNode(Node):
    """Merge hand-direct JointState commands into a full robot JointState."""

    def __init__(self) -> None:
        super().__init__("dexia_command_joint_states")

        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("arm_cmd_topic", "/dexia/command/joints")
        self.declare_parameter("gripper_cmd_topic", "/dexia/command/gripper")
        self.declare_parameter("publish_rate_hz", 50.0)
        # Aligné sur dexia.srdf : ouvert = 0 m, fermé = 0.02 m (prismatique URDF).
        self.declare_parameter("gripper_open_m", 0.0)
        self.declare_parameter("gripper_close_m", 0.02)
        self.declare_parameter(
            "arm_joint_names",
            [f"joint_{i}" for i in range(1, 7)],
        )
        self.declare_parameter("gripper_joint_left", "joint_7_left")
        self.declare_parameter("gripper_joint_right", "joint_7_right")

        self._out_topic = str(self.get_parameter("joint_states_topic").value)
        self._arm_topic = str(self.get_parameter("arm_cmd_topic").value)
        self._grip_topic = str(self.get_parameter("gripper_cmd_topic").value)
        rate = max(10.0, float(self.get_parameter("publish_rate_hz").value))
        self._open_m = float(self.get_parameter("gripper_open_m").value)
        self._close_m = float(self.get_parameter("gripper_close_m").value)
        self._arm_names: List[str] = [
            str(x) for x in self.get_parameter("arm_joint_names").value
        ]
        self._jg_left = str(self.get_parameter("gripper_joint_left").value)
        self._jg_right = str(self.get_parameter("gripper_joint_right").value)

        self._lock = threading.Lock()
        self._positions: Dict[str, float] = {n: 0.0 for n in self._arm_names}
        self._positions[self._jg_left] = self._open_m
        self._positions[self._jg_right] = self._open_m

        self.create_subscription(JointState, self._arm_topic, self._on_arm, 10)
        self.create_subscription(String, self._grip_topic, self._on_gripper, 10)
        self._pub = self.create_publisher(JointState, self._out_topic, 10)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f"dexia_command_joint_states: {self._arm_topic} + {self._grip_topic} -> {self._out_topic}"
        )

    def _on_arm(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position) or not msg.name:
            return
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                if n in self._positions:
                    self._positions[n] = float(p)

    def _on_gripper(self, msg: String) -> None:
        raw = (msg.data or "").strip().lower()
        if raw in {"open", "ouvrir"}:
            g = self._open_m
        elif raw in {"close", "closed", "fermer"}:
            g = self._close_m
        else:
            return
        with self._lock:
            self._positions[self._jg_left] = g
            self._positions[self._jg_right] = g

    def _tick(self) -> None:
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        with self._lock:
            order = list(self._arm_names) + [self._jg_left, self._jg_right]
            for jn in order:
                out.name.append(jn)
                out.position.append(float(self._positions.get(jn, 0.0)))
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DexiaCommandJointStatesNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
