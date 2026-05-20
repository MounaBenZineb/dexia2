#!/usr/bin/env python3
"""Manual joint calibration helper: publish MODE/SPD then one servo angle on /joint_command."""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class JointCalibrationNode(Node):
    def __init__(self) -> None:
        super().__init__("joint_calibration_node")
        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("auto_mode", True)
        self.declare_parameter("speed", 25)
        self.declare_parameter("servo_index", 1)
        self.declare_parameter("angle_deg", 90.0)
        self.declare_parameter("repeat", 3)
        self.declare_parameter("period_sec", 0.2)

        self._topic = str(self.get_parameter("joint_command_topic").value)
        self._auto = bool(self.get_parameter("auto_mode").value)
        self._speed = int(self.get_parameter("speed").value)
        self._servo = int(self.get_parameter("servo_index").value)
        self._angle = float(self.get_parameter("angle_deg").value)
        self._repeat = max(1, int(self.get_parameter("repeat").value))
        self._period = float(self.get_parameter("period_sec").value)
        self._count = 0
        self._phase = 0

        self._pub = self.create_publisher(String, self._topic, 10)
        self._timer = self.create_timer(self._period, self._tick)
        self.get_logger().info(
            f"Calibration step -> MODE={1 if self._auto else 0} SPD={self._speed} "
            f"servo={self._servo} angle={self._angle:.1f} repeat={self._repeat}"
        )

    def _send(self, payload: str) -> None:
        self._pub.publish(String(data=payload))

    def _tick(self) -> None:
        if self._phase == 0:
            self._send(f"MODE {1 if self._auto else 0}")
            self._phase = 1
            return
        if self._phase == 1:
            self._send(f"SPD {self._speed}")
            self._phase = 2
            return
        if self._count < self._repeat:
            self._send(f"{self._servo} {self._angle:.1f}")
            self._count += 1
            return
        self.get_logger().info("Calibration step sent. Exiting.")
        raise SystemExit


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointCalibrationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
