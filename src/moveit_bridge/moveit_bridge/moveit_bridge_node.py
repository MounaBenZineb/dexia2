#!/usr/bin/env python3
"""ROS2 bridge: DeXia interface <-> MoveIt/ros2_control."""

from __future__ import annotations

from typing import Optional

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class MoveItBridgeNode(Node):
    """Forward DeXia commands to controllers and republish filtered robot states."""

    def __init__(self) -> None:
        super().__init__("moveit_bridge")

        self.declare_parameter("arm_joint_names", [f"joint_{i + 1}" for i in range(6)])
        self.declare_parameter("gripper_joint_name", "joint_7_left")
        self.declare_parameter("arm_cmd_topic", "/dexia/command/joints")
        self.declare_parameter("gripper_cmd_topic", "/dexia/command/gripper")
        self.declare_parameter("joint_states_in_topic", "/joint_states")
        self.declare_parameter("joint_states_out_topic", "/dexia/state/joints")
        self.declare_parameter("arm_trajectory_topic", "/arm_controller/joint_trajectory")
        self.declare_parameter("gripper_action_name", "/gripper_controller/gripper_cmd")
        self.declare_parameter("command_duration_sec", 0.25)
        self.declare_parameter("min_command_period_sec", 0.06)
        self.declare_parameter("gripper_open_position", 0.0)
        self.declare_parameter("gripper_close_position", 0.02)
        self.declare_parameter("gripper_max_effort", 10.0)

        self._arm_joint_names = [str(x) for x in self.get_parameter("arm_joint_names").value]
        self._gripper_joint_name = str(self.get_parameter("gripper_joint_name").value)
        self._arm_cmd_topic = str(self.get_parameter("arm_cmd_topic").value)
        self._gripper_cmd_topic = str(self.get_parameter("gripper_cmd_topic").value)
        self._joint_states_in_topic = str(self.get_parameter("joint_states_in_topic").value)
        self._joint_states_out_topic = str(self.get_parameter("joint_states_out_topic").value)
        self._arm_trajectory_topic = str(self.get_parameter("arm_trajectory_topic").value)
        self._gripper_action_name = str(self.get_parameter("gripper_action_name").value)

        self._command_duration_sec = float(self.get_parameter("command_duration_sec").value)
        self._min_command_period_sec = float(self.get_parameter("min_command_period_sec").value)
        self._gripper_open_position = float(self.get_parameter("gripper_open_position").value)
        self._gripper_close_position = float(self.get_parameter("gripper_close_position").value)
        self._gripper_max_effort = float(self.get_parameter("gripper_max_effort").value)

        self._last_arm_cmd_ns = 0

        self._arm_pub = self.create_publisher(JointTrajectory, self._arm_trajectory_topic, 10)
        self._state_pub = self.create_publisher(JointState, self._joint_states_out_topic, 10)

        self._arm_sub = self.create_subscription(
            JointState,
            self._arm_cmd_topic,
            self._on_arm_command,
            10,
        )
        self._gripper_sub = self.create_subscription(
            String,
            self._gripper_cmd_topic,
            self._on_gripper_command,
            10,
        )
        self._state_sub = self.create_subscription(
            JointState,
            self._joint_states_in_topic,
            self._on_joint_states,
            10,
        )

        self._gripper_client = ActionClient(self, GripperCommand, self._gripper_action_name)

        self.get_logger().info(
            "moveit_bridge ready | "
            f"cmd={self._arm_cmd_topic} gripper_cmd={self._gripper_cmd_topic} "
            f"traj={self._arm_trajectory_topic} state={self._joint_states_out_topic}"
        )

    def _extract_arm_positions(self, msg: JointState) -> Optional[list[float]]:
        if len(msg.name) == len(msg.position) and msg.name:
            name_to_pos = {n: float(p) for n, p in zip(msg.name, msg.position)}
            if all(j in name_to_pos for j in self._arm_joint_names):
                return [name_to_pos[j] for j in self._arm_joint_names]

        if len(msg.position) >= len(self._arm_joint_names):
            return [float(msg.position[i]) for i in range(len(self._arm_joint_names))]

        return None

    def _publish_arm_trajectory(self, joints: list[float], duration_s: float) -> None:
        msg = JointTrajectory()
        msg.joint_names = list(self._arm_joint_names)

        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints]

        sec = int(duration_s)
        nanosec = int(round((duration_s - sec) * 1e9))
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)

        msg.points = [point]
        self._arm_pub.publish(msg)

    def _on_arm_command(self, msg: JointState) -> None:
        joints = self._extract_arm_positions(msg)
        if joints is None:
            return

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_arm_cmd_ns < int(self._min_command_period_sec * 1e9):
            return

        self._last_arm_cmd_ns = now_ns
        duration_s = max(self._command_duration_sec, self._min_command_period_sec)
        self._publish_arm_trajectory(joints, duration_s)

    def _send_gripper_goal(self, position: float) -> None:
        if not self._gripper_client.wait_for_server(timeout_sec=0.2):
            self.get_logger().warn(
                f"gripper action server unavailable: {self._gripper_action_name}"
            )
            return

        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self._gripper_max_effort)
        self._gripper_client.send_goal_async(goal)

    def _on_gripper_command(self, msg: String) -> None:
        raw = msg.data.strip().lower()
        if raw in {"open", "ouvrir"}:
            position = self._gripper_open_position
        elif raw in {"close", "closed", "fermer"}:
            position = self._gripper_close_position
        else:
            try:
                position = float(raw)
            except ValueError:
                self.get_logger().warn(f"invalid gripper command: '{msg.data}'")
                return

        self._send_gripper_goal(position)

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position) or not msg.name:
            return

        name_to_pos = {n: float(p) for n, p in zip(msg.name, msg.position)}

        out = JointState()
        out.header = msg.header

        for joint_name in self._arm_joint_names:
            if joint_name in name_to_pos:
                out.name.append(joint_name)
                out.position.append(name_to_pos[joint_name])

        if self._gripper_joint_name in name_to_pos:
            out.name.append(self._gripper_joint_name)
            out.position.append(name_to_pos[self._gripper_joint_name])

        if not out.name:
            return

        self._state_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MoveItBridgeNode()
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
