#!/usr/bin/env python3
"""
Bridge ROS2 MoveIt/RViz -> Arduino (bras réel).

Important:
- Ce nœud lit les positions depuis /joint_states (issues des contrôleurs MoveIt/ros2_control).
- Il n'expose PAS d'action FollowJointTrajectory pour éviter le conflit avec arm_controller.
- Il convertit ensuite les joints URDF (joint_1..joint_7_left) en commandes série Arduino:
    "<servo_index> <angle_deg>\\n"
"""

import math
import threading
import time
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState
import serial
import serial.tools.list_ports


# Serial
SERIAL_PORT = "/dev/ttyACM0"
BAUD_RATE = 9600
SERIAL_TIMEOUT = 2.0

# Arduino motion mode
DEFAULT_SPEED = 50
AUTO_MODE = True

# Arduino MODE 1 requires a full set of 7 commands before motion starts.
# We therefore send joint commands in batches (all joints together).
SEND_PERIOD_SEC = 0.10
DEADBAND_DEG = 0.2

# URDF joints -> Arduino servo index (1..7)
JOINT_TO_SERVO: Dict[str, int] = {
    "joint_1": 7,       # base
    "joint_2": 4,       # shoulder
    "joint_3": 5,       # elbow
    "joint_4": 6,       # forearm roll
    "joint_5": 3,       # wrist pitch
    "joint_6": 2,       # wrist roll
    "joint_7_left": 1,  # gripper
}

# URDF limits used for normalization into [0..180] degrees for Arduino
JOINT_LIMITS: Dict[str, tuple] = {
    "joint_1": (-1.57079633, 1.57079633),
    "joint_2": (-1.57079633, 1.57079633),
    "joint_3": (-1.57079633, 1.57079633),
    "joint_4": (-1.57079633, 1.57079633),
    "joint_5": (-1.57079633, 1.57079633),
    "joint_6": (-1.57079633, 1.57079633),
    "joint_7_left": (0.0, 0.02),  # prismatic (m)
}

# Set True for joints that need inversion (if real motion is reversed)
JOINT_INVERT: Dict[str, bool] = {
    "joint_1": False,
    "joint_2": False,
    "joint_3": False,
    "joint_4": False,
    "joint_5": False,
    "joint_6": False,
    "joint_7_left": True,  # user requested inverted gripper direction
}

JOINT_NAMES = list(JOINT_TO_SERVO.keys())


def joint_to_deg(value: float, joint_name: str) -> float:
    lo, hi = JOINT_LIMITS[joint_name]
    if hi <= lo:
        return 90.0
    clamped = max(lo, min(hi, value))
    ratio = (clamped - lo) / (hi - lo)
    if JOINT_INVERT.get(joint_name, False):
        ratio = 1.0 - ratio
    return round(180.0 * ratio, 1)


class ArduinoBridge(Node):
    def __init__(self):
        super().__init__("arduino_bridge")
        self.get_logger().info("Arduino bridge start...")

        self.serial_port: Optional[serial.Serial] = None
        self._serial_lock = threading.Lock()
        self._connect_serial()

        self._target_deg: Dict[str, float] = {j: 90.0 for j in JOINT_NAMES}
        self._sent_deg: Dict[str, Optional[float]] = {j: None for j in JOINT_NAMES}
        self._have_joint_state = False
        self._pending_batch = False
        self._last_info_time = time.time()
        self._tx_count = 0
        self._rx_count = 0

        # Listen to executed robot states (sensor-data QoS for compatibility)
        self._js_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self._on_joint_states,
            qos_profile_sensor_data,
        )
        # Also listen controller desired states to guarantee repeated Execute cycles.
        self._arm_state_sub = self.create_subscription(
            JointTrajectoryControllerState,
            "/arm_controller/state",
            self._on_arm_state,
            10,
        )
        self._gripper_state_sub = self.create_subscription(
            JointTrajectoryControllerState,
            "/gripper_controller/state",
            self._on_gripper_state,
            10,
        )

        # Send full batch at controlled period
        self._tx_timer = self.create_timer(SEND_PERIOD_SEC, self._tx_batch_if_needed)

        if self.serial_port:
            self._send_serial(f"MODE {1 if AUTO_MODE else 0}")
            time.sleep(0.1)
            self._send_serial(f"SPD {DEFAULT_SPEED}")
            time.sleep(0.1)
            self.get_logger().info(
                f"Serial ready on {self.serial_port.port} | mode={'AUTO' if AUTO_MODE else 'DIRECT'} speed={DEFAULT_SPEED}"
            )
        else:
            self.get_logger().warn("No Arduino serial port found: running in dry-run mode.")

        self.get_logger().info("Bridge ready. Waiting for /joint_states from MoveIt execution.")

    def _connect_serial(self):
        ports_to_try = [SERIAL_PORT]
        available = [p.device for p in serial.tools.list_ports.comports()]
        if SERIAL_PORT not in available:
            auto_ports = [
                p.device
                for p in serial.tools.list_ports.comports()
                if "ttyACM" in p.device or "ttyUSB" in p.device or "Arduino" in (p.description or "")
            ]
            if auto_ports:
                ports_to_try = auto_ports
                self.get_logger().warn(
                    f"{SERIAL_PORT} not found, trying {auto_ports[0]}"
                )

        for dev in ports_to_try:
            try:
                self.serial_port = serial.Serial(dev, BAUD_RATE, timeout=SERIAL_TIMEOUT)
                time.sleep(2.0)  # Arduino reset after serial open
                self.serial_port.reset_input_buffer()
                return
            except serial.SerialException as exc:
                self.get_logger().error(f"Cannot open {dev}: {exc}")

    def _send_serial(self, command: str):
        if self.serial_port and self.serial_port.is_open:
            with self._serial_lock:
                try:
                    self.serial_port.write((command + "\n").encode("utf-8"))
                except serial.SerialException as exc:
                    self.get_logger().error(f"Serial write failed: {exc}")
        else:
            self.get_logger().debug(f"[DRY] {command}")

    def _on_joint_states(self, msg: JointState):
        updated = False
        for name, pos in zip(msg.name, msg.position):
            if name in JOINT_TO_SERVO:
                self._target_deg[name] = joint_to_deg(pos, name)
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _on_arm_state(self, msg: JointTrajectoryControllerState):
        updated = False
        for name, pos in zip(msg.joint_names, msg.desired.positions):
            if name in JOINT_TO_SERVO:
                self._target_deg[name] = joint_to_deg(pos, name)
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _on_gripper_state(self, msg: JointTrajectoryControllerState):
        updated = False
        for name, pos in zip(msg.joint_names, msg.desired.positions):
            if name in JOINT_TO_SERVO:
                self._target_deg[name] = joint_to_deg(pos, name)
                updated = True
        if updated:
            self._rx_count += 1
            self._have_joint_state = True
            self._pending_batch = True

    def _tx_batch_if_needed(self):
        if not JOINT_NAMES or not self._have_joint_state or not self._pending_batch:
            return

        # If nothing changed enough, skip this batch.
        changed = False
        for name in JOINT_NAMES:
            prev = self._sent_deg[name]
            target = self._target_deg[name]
            if prev is None or abs(target - prev) >= DEADBAND_DEG:
                changed = True
                break
        if not changed:
            self._pending_batch = False
            return

        # MODE 1 on Arduino: send all 7 joints, then Arduino starts motion.
        for name in JOINT_NAMES:
            servo = JOINT_TO_SERVO[name]
            target = max(0.0, min(180.0, self._target_deg[name]))
            cmd = f"{servo} {target:.1f}"
            self._send_serial(cmd)
            self._sent_deg[name] = target
            self._tx_count += 1

        now = time.time()
        if self._tx_count <= 28 or (now - self._last_info_time > 2.0):
            self.get_logger().info(
                f"TX batch 7 joints -> Arduino (rx={self._rx_count}, tx={self._tx_count})"
            )
            self._last_info_time = now
        self._pending_batch = False

    def destroy_node(self):
        if self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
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
