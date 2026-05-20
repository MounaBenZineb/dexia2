#!/usr/bin/env python3
"""Expose FollowJointTrajectory action servers for Dexia; stream batches to /joint_command."""

from __future__ import annotations

import threading
import time
import math
from typing import Dict, List, Optional

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
from trajectory_msgs.msg import JointTrajectory

from moveit_bridge.dexia_servo_mapping import JOINT_LIMITS, JOINT_ORDER, JOINT_TO_SERVO, joint_to_deg


def _duration_to_sec(d: Duration) -> float:
    return float(d.sec) + float(d.nanosec) * 1e-9


def _clamp_arm_rad(joint_name: str, q: float) -> float:
    lo, hi = JOINT_LIMITS.get(joint_name, (-math.pi / 2.0, math.pi / 2.0))
    return max(float(lo), min(float(hi), q))


def _clamp_gripper_m(q: float) -> float:
    return max(0.0, min(0.02, q))


class DexiaTrajectoryBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("dexia_trajectory_bridge")

        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("publish_joint_states", True)
        self.declare_parameter("arm_action_name", "dexia_arm_controller/follow_joint_trajectory")
        self.declare_parameter("gripper_action_name", "dexia_gripper_controller/follow_joint_trajectory")
        self.declare_parameter("arm_joint_trajectory_topic", "/dexia_arm_controller/joint_trajectory")
        self.declare_parameter("gripper_joint_trajectory_topic", "/dexia_gripper_controller/joint_trajectory")
        self.declare_parameter("min_point_delay_sec", 0.02)
        self.declare_parameter("last_point_settle_sec", 0.08)
        self.declare_parameter("gripper_default_open_m", 0.0)
        self.declare_parameter("subscribe_joint_states", False)
        # MoveIt Servo publishes many short JointTrajectory messages; do not sleep in the callback.
        self.declare_parameter("streaming_joint_trajectory", True)
        self.declare_parameter("servo_stream_dt_fallback", 0.028)
        self.declare_parameter("joint_2_mirror_servo_index", -1)
        self.declare_parameter("joint_2_mirror_invert", False)
        self.declare_parameter("joint_2_mirror_deg_offset", 0.0)

        self._cmd_topic = str(self.get_parameter("joint_command_topic").value)
        self._js_topic = str(self.get_parameter("joint_states_topic").value)
        self._publish_js = bool(self.get_parameter("publish_joint_states").value)
        arm_action = str(self.get_parameter("arm_action_name").value).lstrip("/")
        grip_action = str(self.get_parameter("gripper_action_name").value).lstrip("/")
        arm_traj_topic = str(self.get_parameter("arm_joint_trajectory_topic").value)
        grip_traj_topic = str(self.get_parameter("gripper_joint_trajectory_topic").value)
        self._min_delay = float(self.get_parameter("min_point_delay_sec").value)
        self._settle = float(self.get_parameter("last_point_settle_sec").value)
        grip_def = float(self.get_parameter("gripper_default_open_m").value)
        self._streaming_traj = bool(self.get_parameter("streaming_joint_trajectory").value)
        self._dt_fb = float(self.get_parameter("servo_stream_dt_fallback").value)
        self._j2_mirror_servo = int(self.get_parameter("joint_2_mirror_servo_index").value)
        self._j2_mirror_invert = bool(self.get_parameter("joint_2_mirror_invert").value)
        self._j2_mirror_off = float(self.get_parameter("joint_2_mirror_deg_offset").value)

        self._deg_offsets: Dict[str, float] = {j: 0.0 for j in JOINT_ORDER}
        self._deg_scales: Dict[str, float] = {j: 1.0 for j in JOINT_ORDER}
        for j in JOINT_ORDER:
            p = f"calib_deg_offset_{j}"
            self.declare_parameter(p, 0.0)
            self._deg_offsets[j] = float(self.get_parameter(p).value)
            ps = f"calib_deg_scale_{j}"
            self.declare_parameter(ps, 1.0)
            self._deg_scales[j] = float(self.get_parameter(ps).value)

        self._lock = threading.Lock()
        _defaults: Dict[str, float] = {
            "joint_1": 0.0,
            "joint_2": 0.0,
            "joint_3": 0.0,
            "joint_4": 0.0,
            "joint_5": 0.0,
            "joint_6": 0.0,
            "joint_7_left": grip_def,
        }
        for jn, jv in _defaults.items():
            self.declare_parameter(f"initial_{jn}", jv)
        self._joint_positions: Dict[str, float] = {
            jn: float(self.get_parameter(f"initial_{jn}").value) for jn in _defaults
        }
        # MoveIt Servo (applyJointUpdate) exige |velocity| == |position| sur l'état interne ;
        # le CurrentStateMonitor avec dynamics copie aussi les vitesses depuis /joint_states.
        self._prev_js_pos: Dict[str, float] = dict(self._joint_positions)
        self._last_js_stamp_ns: Optional[int] = None

        self._cmd_pub = self.create_publisher(String, self._cmd_topic, 10)
        self._js_pub = self.create_publisher(JointState, self._js_topic, qos_profile_sensor_data)

        self._cb_group = ReentrantCallbackGroup()
        if bool(self.get_parameter("subscribe_joint_states").value):
            self.create_subscription(
                JointState,
                self._js_topic,
                self._on_joint_states,
                qos_profile_sensor_data,
                callback_group=self._cb_group,
            )

        self._arm_server = ActionServer(
            self,
            FollowJointTrajectory,
            arm_action,
            execute_callback=self._execute_arm,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self._grip_server = ActionServer(
            self,
            FollowJointTrajectory,
            grip_action,
            execute_callback=self._execute_gripper,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointTrajectory,
            arm_traj_topic,
            self._on_arm_joint_trajectory,
            20,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointTrajectory,
            grip_traj_topic,
            self._on_gripper_joint_trajectory,
            20,
            callback_group=self._cb_group,
        )

        self._publish_joint_state()
        # Publish joint states continuously so MoveIt always has fresh data
        self._js_timer = self.create_timer(0.05, self._publish_joint_state)
        self.get_logger().info(
            f"Dexia trajectory bridge | actions [{arm_action}] [{grip_action}] "
            f"| topics [{arm_traj_topic}] [{grip_traj_topic}] -> {self._cmd_topic} "
            f"| streaming_joint_trajectory={self._streaming_traj} | js @20Hz"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                if n in self._joint_positions:
                    self._joint_positions[n] = float(p)

    def _publish_joint_state(self) -> None:
        if not self._publish_js:
            return
        now = self.get_clock().now()
        stamp_ns = now.nanoseconds
        dt = 0.03
        if self._last_js_stamp_ns is not None:
            dt = max(1e-4, (stamp_ns - self._last_js_stamp_ns) * 1e-9)
        self._last_js_stamp_ns = stamp_ns

        msg = JointState()
        msg.header.stamp = now.to_msg()
        with self._lock:
            for j in JOINT_ORDER:
                pos = float(self._joint_positions[j])
                msg.name.append(j)
                msg.position.append(pos)
                prev = self._prev_js_pos.get(j, pos)
                msg.velocity.append((pos - prev) / dt)
                self._prev_js_pos[j] = pos
            # MoveIt attend aussi joint_7_right (miroir de la pince dans l'URDF).
            if "joint_7_left" in self._joint_positions:
                gpos = float(self._joint_positions["joint_7_left"])
                msg.name.append("joint_7_right")
                msg.position.append(gpos)
                prev_g = self._prev_js_pos.get("joint_7_right", gpos)
                msg.velocity.append((gpos - prev_g) / dt)
                self._prev_js_pos["joint_7_right"] = gpos
        self._js_pub.publish(msg)

    def _send_servo_batch(self) -> None:
        with self._lock:
            snap = dict(self._joint_positions)
        for j in JOINT_ORDER:
            deg = joint_to_deg(snap[j], j, deg_offsets=self._deg_offsets, deg_scales=self._deg_scales)
            servo = JOINT_TO_SERVO[j]
            self._cmd_pub.publish(String(data=f"{servo} {deg:.1f}"))
            if j == "joint_2" and self._j2_mirror_servo > 0:
                d2 = 180.0 - deg if self._j2_mirror_invert else deg
                d2 = max(0.0, min(180.0, d2 + self._j2_mirror_off))
                self._cmd_pub.publish(String(data=f"{self._j2_mirror_servo} {d2:.1f}"))
        self._publish_joint_state()

    def _apply_traj_point(self, joint_names: List[str], point, dt: float) -> None:
        """Applique positions absolues ; si absentes, intègre vitesses (sortie fréquente MoveIt Servo)."""
        with self._lock:
            for idx, name in enumerate(joint_names):
                if name not in self._joint_positions:
                    continue
                has_pos = idx < len(point.positions)
                has_vel = idx < len(point.velocities)
                if has_pos:
                    self._joint_positions[name] = float(point.positions[idx])
                elif has_vel and dt > 1e-6:
                    self._joint_positions[name] += float(point.velocities[idx]) * dt
                if name == "joint_7_left":
                    self._joint_positions[name] = _clamp_gripper_m(self._joint_positions[name])
                else:
                    self._joint_positions[name] = _clamp_arm_rad(name, self._joint_positions[name])

    def _run_trajectory(
        self,
        goal_handle,
        traj: JointTrajectory,
    ) -> FollowJointTrajectory.Result:
        result = FollowJointTrajectory.Result()
        joint_names = list(traj.joint_names)
        points = list(traj.points)
        if not points:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            goal_handle.succeed()
            return result

        total_t: List[float] = [_duration_to_sec(pt.time_from_start) for pt in points]

        for i, pt in enumerate(points):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                return result

            dt_seg = self._dt_fb
            if i + 1 < len(points):
                dt_seg = max(1e-4, total_t[i + 1] - total_t[i])
            elif i > 0:
                dt_seg = max(1e-4, total_t[i] - total_t[i - 1])
            elif total_t and total_t[0] > 1e-6:
                dt_seg = max(1e-4, total_t[0])
            self._apply_traj_point(joint_names, pt, dt_seg)
            self._send_servo_batch()

            feedback = FollowJointTrajectory.Feedback()
            feedback.header.stamp = self.get_clock().now().to_msg()
            feedback.joint_names = list(JOINT_ORDER)
            pt_fb = JointTrajectoryPoint()
            with self._lock:
                pt_fb.positions = [float(self._joint_positions[j]) for j in JOINT_ORDER]
            feedback.actual = pt_fb
            feedback.desired = pt_fb
            err = JointTrajectoryPoint()
            err.positions = [0.0] * len(JOINT_ORDER)
            feedback.error = err
            goal_handle.publish_feedback(feedback)

            if i + 1 < len(points):
                dt = max(self._min_delay, total_t[i + 1] - total_t[i])
                end = time.monotonic() + dt
                while time.monotonic() < end:
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                        return result
                    time.sleep(0.01)
            else:
                time.sleep(self._settle)

        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        goal_handle.succeed()
        return result

    def _run_trajectory_topic(self, traj: JointTrajectory, allowed: set[str]) -> None:
        joint_names = [j for j in traj.joint_names if j in allowed]
        if not joint_names or not traj.points:
            return

        if self._streaming_traj:
            last_pt = traj.points[-1]
            dt_stream = self._dt_fb
            if len(traj.points) >= 2:
                t1 = _duration_to_sec(traj.points[-1].time_from_start)
                t0 = _duration_to_sec(traj.points[-2].time_from_start)
                dt_stream = max(1e-4, t1 - t0)
            else:
                ts = _duration_to_sec(last_pt.time_from_start)
                if ts > 1e-6:
                    dt_stream = ts
            self._apply_traj_point(joint_names, last_pt, dt_stream)
            self._send_servo_batch()
            return

        total_t: List[float] = [_duration_to_sec(pt.time_from_start) for pt in traj.points]
        for i, pt in enumerate(traj.points):
            dt_seg = self._dt_fb
            if i + 1 < len(traj.points):
                dt_seg = max(1e-4, total_t[i + 1] - total_t[i])
            elif i > 0:
                dt_seg = max(1e-4, total_t[i] - total_t[i - 1])
            elif total_t and total_t[0] > 1e-6:
                dt_seg = max(1e-4, total_t[0])
            self._apply_traj_point(joint_names, pt, dt_seg)
            self._send_servo_batch()
            if i + 1 < len(traj.points):
                dt = max(self._min_delay, total_t[i + 1] - total_t[i])
                time.sleep(max(0.0, dt))
            else:
                time.sleep(self._settle)

    def _goal_cb(self, _unused) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _unused) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_arm(self, goal_handle):
        traj = goal_handle.request.trajectory
        valid = [j for j in traj.joint_names if j in self._joint_positions and j != "joint_7_left"]
        if not valid:
            goal_handle.abort()
            r = FollowJointTrajectory.Result()
            r.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            return r
        return self._run_trajectory(goal_handle, traj)

    def _execute_gripper(self, goal_handle):
        traj = goal_handle.request.trajectory
        if "joint_7_left" not in traj.joint_names:
            goal_handle.abort()
            r = FollowJointTrajectory.Result()
            r.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            return r
        return self._run_trajectory(goal_handle, traj)

    def _on_arm_joint_trajectory(self, msg: JointTrajectory) -> None:
        allowed = {j for j in self._joint_positions.keys() if j != "joint_7_left"}
        self._run_trajectory_topic(msg, allowed)

    def _on_gripper_joint_trajectory(self, msg: JointTrajectory) -> None:
        self._run_trajectory_topic(msg, {"joint_7_left"})


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DexiaTrajectoryBridgeNode()
    execu = MultiThreadedExecutor(num_threads=4)
    execu.add_node(node)
    try:
        execu.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
