"""ROS 2 bridge, optional MoveIt 2 planning, and motion orchestration."""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Any, Optional

import numpy as np

from dexia_robot_interface.robot.kinematics import (
    JointStateArm,
    end_effector_pose_from_resolved_urdf,
    load_urdf_joint_limits_full,
    rotation_matrix_to_rpy,
    simple_6dof_forward_kinematics,
)
from dexia_robot_interface.robot.ros_graph_utils import joint_states_publisher_count
from dexia_robot_interface.robot.serial_comm import SerialArduinoBridge
from dexia_robot_interface.robot.urdf_paths import resolve_default_urdf_path

try:
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import GripperCommand
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
except ImportError:  # pragma: no cover
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    Duration = None  # type: ignore
    ActionClient = None  # type: ignore
    GripperCommand = None  # type: ignore
    String = None  # type: ignore

try:
    from control_msgs.action import FollowJointTrajectory
except ImportError:  # pragma: no cover
    FollowJointTrajectory = None  # type: ignore

try:
    from moveit_py import MoveItPy  # type: ignore
except ImportError:  # pragma: no cover
    MoveItPy = None  # type: ignore


class DexiaRobotController:
    """
    Coordinates joint state, optional ROS 2 / MoveIt 2, and Arduino serial.

    When ROS 2 is unavailable, the controller runs in *simulation* mode with
    internal joint state only.
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._joints = JointStateArm()
        self._serial = SerialArduinoBridge()
        self._stop_flag = threading.Event()
        self._estop = False
        self._robot_ok = True
        self._ros_node: Optional[Any] = None
        self._executor: Optional[Any] = None
        self._spin_thread: Optional[threading.Thread] = None
        self._moveit: Optional[Any] = None
        self._joint_sub = None
        self._bridge_state_sub = None
        self._joint_state_pub = None
        self._robot_description_pub = None
        self._traj_pub = None
        self._traj_action_client = None
        self._bridge_joint_cmd_pub = None
        self._bridge_gripper_cmd_pub = None
        self._gripper_action_client = None
        self._use_ros = False

        self._feedback_version = 0
        self._last_live_cmd_ts = 0.0

        # Defaults match ``ros2 launch moveit_resources_panda_moveit_config demo.launch.py``
        # (controller ``arm_controller`` → topic + FollowJointTrajectory action).
        self._arm_trajectory_topic = os.environ.get(
            "DEXIA_ARM_TRAJECTORY_TOPIC", "/arm_controller/joint_trajectory"
        ).strip()
        # ros2_control: prefer FollowJointTrajectory (same as MoveIt / RViz MotionPlanning).
        self._arm_trajectory_action = os.environ.get(
            "DEXIA_ARM_TRAJECTORY_ACTION", "/arm_controller/follow_joint_trajectory"
        ).strip()
        self._bridge_joint_cmd_topic = os.environ.get(
            "DEXIA_BRIDGE_JOINT_CMD_TOPIC", "/dexia/command/joints"
        )
        self._bridge_state_topic = os.environ.get(
            "DEXIA_BRIDGE_STATE_TOPIC", "/dexia/state/joints"
        )
        self._bridge_gripper_topic = os.environ.get(
            "DEXIA_BRIDGE_GRIPPER_CMD_TOPIC", "/dexia/command/gripper"
        )
        self._gripper_action_name = os.environ.get(
            "DEXIA_GRIPPER_ACTION", "/gripper_controller/gripper_cmd"
        )
        self._live_cmd_period_s = float(os.environ.get("DEXIA_LIVE_CMD_PERIOD", "0.08"))
        self._gripper_open_pos = float(os.environ.get("DEXIA_GRIPPER_OPEN", "0.02"))
        self._gripper_close_pos = float(os.environ.get("DEXIA_GRIPPER_CLOSE", "0.0"))
        # When >1 publisher on /joint_states, publishing here causes TF jitter; auto-skip after detection.
        self._joint_pub_conflict_check_ts = 0.0
        self._skip_joint_state_publish = False
        self._arm_joint_limits: dict[str, tuple[float, float]] = {}
        # Must match moveit_controllers.yaml / ros2_controllers.yaml joint order (radians).
        self._arm_joint_names: list[str] = self._parse_arm_joint_names()
        self._gripper_joint_name: str = os.environ.get(
            "DEXIA_GRIPPER_JOINT_NAME", "joint_7_left"
        ).strip() or "joint_7_left"
        self._traj_action_server_ok: Optional[bool] = None
        self._logged_ros_arm_interface: bool = False
        self._load_arm_joint_limits_from_urdf()

    @staticmethod
    def _parse_arm_joint_names() -> list[str]:
        raw = os.environ.get("DEXIA_ARM_JOINT_NAMES", "").strip()
        if raw:
            parts = [p.strip() for p in raw.split(",") if p.strip()]
            if len(parts) == 6:
                return parts
            import sys

            print(
                f"[dexia] DEXIA_ARM_JOINT_NAMES must list exactly 6 arm joints (got {len(parts)}); "
                "using default joint_1..joint_6.",
                file=sys.stderr,
            )
        return [f"joint_{i + 1}" for i in range(6)]

    @property
    def joint_names(self) -> list[str]:
        """Names sent on FollowJointTrajectory / JointTrajectory (same order as slider arm DOF)."""
        return list(self._arm_joint_names)

    def _load_arm_joint_limits_from_urdf(self) -> None:
        path = resolve_default_urdf_path()
        if not path:
            return
        lim = load_urdf_joint_limits_full(path)
        if not lim:
            return
        out: dict[str, tuple[float, float]] = {}
        for name in self._arm_joint_names:
            e = lim.get(name)
            if not e:
                continue
            jtype = str(e.get("type", ""))
            if jtype not in ("revolute", "continuous"):
                continue
            out[name] = (float(e["lower"]), float(e["upper"]))
        if len(out) == len(self._arm_joint_names):
            self._arm_joint_limits = out

    def _clip_arm_to_limits(self, q: np.ndarray) -> np.ndarray:
        if q.shape[0] != 6:
            return q
        out = q.copy()
        for i, name in enumerate(self._arm_joint_names):
            lim = self._arm_joint_limits.get(name)
            if lim is None:
                out[i] = float(np.clip(out[i], -math.pi, math.pi))
            else:
                out[i] = float(np.clip(out[i], lim[0], lim[1]))
        return out

    # --- lifecycle ---

    def init_ros(self, node_name: str = "dexia_robot_controller") -> bool:
        if rclpy is None:
            return False
        try:
            if not rclpy.ok():
                rclpy.init()
            self._ros_node = Node(node_name)
            # Same QoS as typical ros2_control / Gazebo (BEST_EFFORT); matches robot_state_publisher input.
            joint_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            subscribe_js = os.environ.get("DEXIA_SUBSCRIBE_JOINT_STATES", "1").strip().lower() not in {
                "0",
                "false",
                "no",
                "off",
            }
            self._joint_sub = None
            if subscribe_js:
                self._joint_sub = self._ros_node.create_subscription(
                    JointState,
                    "/joint_states",
                    self._on_joint_states,
                    joint_qos,
                )
            self._bridge_state_sub = self._ros_node.create_subscription(
                JointState,
                self._bridge_state_topic,
                self._on_joint_states,
                10,
            )
            desc_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._joint_state_pub = self._ros_node.create_publisher(
                JointState,
                "/joint_states",
                joint_qos,
            )
            if String is not None:
                self._robot_description_pub = self._ros_node.create_publisher(
                    String,
                    "/robot_description",
                    desc_qos,
                )
            self._traj_pub = self._ros_node.create_publisher(
                JointTrajectory,
                self._arm_trajectory_topic,
                10,
            )
            self._bridge_joint_cmd_pub = self._ros_node.create_publisher(
                JointState,
                self._bridge_joint_cmd_topic,
                10,
            )

            if String is not None:
                self._bridge_gripper_cmd_pub = self._ros_node.create_publisher(
                    String,
                    self._bridge_gripper_topic,
                    10,
                )

            if ActionClient is not None and GripperCommand is not None:
                self._gripper_action_client = ActionClient(
                    self._ros_node,
                    GripperCommand,
                    self._gripper_action_name,
                )

            if (
                ActionClient is not None
                and FollowJointTrajectory is not None
                and self._arm_trajectory_action
            ):
                self._traj_action_client = ActionClient(
                    self._ros_node,
                    FollowJointTrajectory,
                    self._arm_trajectory_action,
                )

            self._executor = rclpy.executors.MultiThreadedExecutor()
            self._executor.add_node(self._ros_node)

            def _spin() -> None:
                while rclpy.ok() and self._ros_node is not None:
                    self._executor.spin_once(timeout_sec=0.05)

            self._spin_thread = threading.Thread(target=_spin, daemon=True)
            self._spin_thread.start()
            self._use_ros = True

            if MoveItPy is not None:
                try:
                    self._moveit = MoveItPy(node_name=f"{node_name}_moveit")
                except Exception:
                    self._moveit = None
            self._log_ros_arm_interface_once()
            return True
        except Exception:
            self._use_ros = False
            return False

    def shutdown_ros(self) -> None:
        if self._ros_node is not None and rclpy is not None:
            try:
                self._ros_node.destroy_node()
            except Exception:
                pass
            self._ros_node = None
        if rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass

    # --- joint state ---

    def _on_joint_states(self, msg: JointState) -> None:
        cur = self._joints.as_list()
        if not msg.position:
            return
        if len(msg.name) == len(msg.position) and msg.name:
            name_to_q = {n: float(p) for n, p in zip(msg.name, msg.position)}
            vals6 = [name_to_q.get(jn, cur[i]) for i, jn in enumerate(self._arm_joint_names)]
            g = name_to_q.get(self._gripper_joint_name, cur[6])
        elif len(msg.position) >= 7:
            vals6 = [float(msg.position[i]) for i in range(6)]
            g = float(msg.position[6])
        elif len(msg.position) >= 6:
            vals6 = [float(msg.position[i]) for i in range(6)]
            g = cur[6]
        else:
            return
        vals = vals6 + [g]
        if all(abs(vals[i] - cur[i]) < 1e-5 for i in range(7)):
            return
        with self._lock:
            self._joints = JointStateArm.from_list(vals)
            self._feedback_version += 1

    def get_current_joint_values(self) -> list[float]:
        with self._lock:
            return self._joints.as_list()

    def get_feedback_version(self) -> int:
        with self._lock:
            return int(self._feedback_version)

    def set_joint_values(self, joints: list[float], sync_sliders: bool = True) -> None:
        if len(joints) not in (6, 7):
            raise ValueError("Expected 6 or 7 joint values")
        with self._lock:
            self._joints = JointStateArm.from_list(joints)

    @property
    def ros_active(self) -> bool:
        return bool(self._use_ros)

    # --- motion ---

    def clear_stop(self) -> None:
        self._stop_flag.clear()

    def request_stop(self) -> None:
        self._stop_flag.set()

    def stop(self) -> None:
        """Alias for ``request_stop`` (shutdown hooks)."""
        self.request_stop()

    def is_stop_requested(self) -> bool:
        return self._stop_flag.is_set()

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self._estop = active
            if active:
                self._stop_flag.set()

    def is_estop(self) -> bool:
        with self._lock:
            return self._estop

    def set_robot_ok(self, ok: bool) -> None:
        with self._lock:
            self._robot_ok = ok

    def is_robot_ok(self) -> bool:
        with self._lock:
            return self._robot_ok

    def send_serial_rad(self, joints_rad: list[float]) -> bool:
        if self.is_estop():
            return False
        return self._serial.send_joint_command_rad(joints_rad)

    def _publisher_has_subscribers(self, pub: Any) -> bool:
        if pub is None:
            return False
        try:
            return int(pub.get_subscription_count()) > 0
        except Exception:
            return False

    def _effective_trajectory_duration(self, duration_s: float, *, live: bool) -> float:
        """MoveIt/ros2_control need nonzero time_from_start; planned moves use a higher floor by default."""
        duration_s = float(max(duration_s, 1e-6))
        if live:
            lo = float(os.environ.get("DEXIA_LIVE_TRAJECTORY_MIN_DURATION_S", "0.2"))
        else:
            lo = float(os.environ.get("DEXIA_PLANNED_TRAJECTORY_MIN_DURATION_S", "1.0"))
        return max(lo, duration_s)

    def _log_ros_arm_interface_once(self) -> None:
        if self._logged_ros_arm_interface or self._ros_node is None:
            return
        self._logged_ros_arm_interface = True
        logger = self._ros_node.get_logger()
        logger.info(
            "DeXia arm → MoveIt / ros2_control: "
            f"FollowJointTrajectory={self._arm_trajectory_action!r}, "
            f"JointTrajectory={self._arm_trajectory_topic!r}, "
            f"joint_names={self._arm_joint_names} (radians). "
            "Override with DEXIA_ARM_TRAJECTORY_ACTION / DEXIA_ARM_JOINT_NAMES if needed."
        )

    def _publish_joint_trajectory(
        self,
        target: list[float],
        duration_s: float,
        *,
        live: bool = False,
    ) -> bool:
        if not self._use_ros or self._ros_node is None or Duration is None:
            return False
        if len(target) != len(self._arm_joint_names):
            self._ros_node.get_logger().warning(
                f"Trajectory positions ({len(target)}) != joint_names ({len(self._arm_joint_names)})"
            )
            return False

        eff_dur = self._effective_trajectory_duration(duration_s, live=live)
        msg = JointTrajectory()
        msg.joint_names = list(self._arm_joint_names)
        point = JointTrajectoryPoint()
        point.positions = [float(x) for x in target]
        sec = int(eff_dur)
        nanosec = int(round((eff_dur - sec) * 1e9))
        point.time_from_start = Duration(sec=sec, nanosec=nanosec)
        msg.points = [point]

        use_topic_only = os.environ.get("DEXIA_ARM_USE_TRAJECTORY_TOPIC_ONLY", "").strip().lower() in {
            "1",
            "true",
            "yes",
            "on",
        }
        if (
            not use_topic_only
            and self._traj_action_client is not None
            and FollowJointTrajectory is not None
        ):
            if self._traj_action_server_ok is None:
                try:
                    wait_s = float(os.environ.get("DEXIA_ARM_TRAJECTORY_ACTION_WAIT_S", "5.0"))
                    self._traj_action_server_ok = self._traj_action_client.wait_for_server(
                        timeout_sec=wait_s
                    )
                except Exception:
                    self._traj_action_server_ok = False
                if not self._traj_action_server_ok:
                    self._ros_node.get_logger().warning(
                        f"No FollowJointTrajectory server at {self._arm_trajectory_action!r}; "
                        "publishing on JointTrajectory topic instead."
                    )
            if self._traj_action_server_ok:
                goal = FollowJointTrajectory.Goal()
                goal.trajectory = msg
                try:
                    self._traj_action_client.send_goal_async(goal)
                    return True
                except Exception as exc:
                    self._ros_node.get_logger().warning(f"FollowJointTrajectory goal failed: {exc}")

        if self._traj_pub is not None:
            self._traj_pub.publish(msg)
            return True
        return False

    def _publish_bridge_joint_command(self, joints: list[float]) -> bool:
        if not self._use_ros or self._bridge_joint_cmd_pub is None or self._ros_node is None:
            return False
        if not self._publisher_has_subscribers(self._bridge_joint_cmd_pub):
            return False

        msg = JointState()
        msg.header.stamp = self._ros_node.get_clock().now().to_msg()
        msg.name = list(self._arm_joint_names)
        msg.position = [float(v) for v in joints]
        self._bridge_joint_cmd_pub.publish(msg)
        return True

    def publish_current_joint_state(self, joints: list[float] | None = None) -> bool:
        if not self._use_ros or self._joint_state_pub is None or self._ros_node is None:
            return False
        if os.environ.get("DEXIA_PUBLISH_JOINT_STATES", "1").strip().lower() in {
            "0",
            "false",
            "no",
            "off",
        }:
            return False

        now = time.time()
        if self._joint_pub_conflict_check_ts == 0.0 or now - self._joint_pub_conflict_check_ts >= 2.0:
            self._joint_pub_conflict_check_ts = now
            n = joint_states_publisher_count()
            if n is not None:
                self._skip_joint_state_publish = n > 1
        if self._skip_joint_state_publish:
            return False

        values = self.get_current_joint_values() if joints is None else list(joints)
        if len(values) == 6:
            values = values + [0.0]
        if len(values) != 7:
            return False

        msg = JointState()
        msg.header.stamp = self._ros_node.get_clock().now().to_msg()
        gj = self._gripper_joint_name
        g = float(values[6])
        if gj == "joint_7_left":
            msg.name = list(self._arm_joint_names) + ["joint_7_left", "joint_7_right"]
            msg.position = [float(v) for v in values[:6]] + [g, g]
        else:
            msg.name = list(self._arm_joint_names) + [gj]
            msg.position = [float(v) for v in values[:6]] + [g]
        self._joint_state_pub.publish(msg)
        return True

    def publish_robot_description(self, urdf_text: str) -> bool:
        if (
            not self._use_ros
            or self._robot_description_pub is None
            or self._ros_node is None
            or String is None
        ):
            return False
        text = urdf_text.strip()
        if not text:
            return False

        msg = String()
        msg.data = text
        self._robot_description_pub.publish(msg)
        return True

    def send_live_joint_command(self, joints: list[float], duration_s: float = 0.18) -> bool:
        """Low-latency command used by slider free-motion mode."""

        if self.is_estop():
            return False
        if len(joints) not in (6, 7):
            return False

        self.set_joint_values(joints)
        arm6 = [float(x) for x in joints[:6]]

        now = time.time()
        should_publish = (now - self._last_live_cmd_ts) >= self._live_cmd_period_s
        if should_publish:
            # Same path as MoveIt: FollowJointTrajectory on arm_controller (see demo.launch.py).
            bridge_first = os.environ.get("DEXIA_LIVE_BRIDGE_FIRST", "").strip().lower() in (
                "1",
                "true",
                "yes",
                "on",
            )
            eff = self._effective_trajectory_duration(max(0.1, duration_s), live=True)
            if bridge_first:
                sent = self._publish_bridge_joint_command(arm6)
                if not sent:
                    sent = self._publish_joint_trajectory(arm6, eff, live=True)
            else:
                sent = self._publish_joint_trajectory(arm6, eff, live=True)
                if not sent:
                    sent = self._publish_bridge_joint_command(arm6)
            self._last_live_cmd_ts = now

        if self._serial.is_open:
            self.send_serial_rad(arm6)

        return True

    def plan_and_execute_joints(
        self,
        target: list[float],
        duration_s: float = 3.0,
    ) -> bool:
        """Plan via MoveIt / ROS trajectory, or apply direct serial motion."""

        if self.is_estop():
            return False
        if len(target) not in (6, 7):
            return False

        if len(target) == 6:
            g0 = self.get_current_joint_values()[6]
            full_t = target + [g0]
        else:
            full_t = list(target)

        self._publish_joint_trajectory(full_t[:6], duration_s, live=False)

        if self._serial.is_open:
            self.send_serial_rad(full_t[:6])

        t0 = time.time()
        start = np.array(self.get_current_joint_values())
        end = np.array(full_t)
        while time.time() - t0 < duration_s:
            if self.is_stop_requested() or self.is_estop():
                return False
            alpha = min(1.0, (time.time() - t0) / max(duration_s, 1e-6))
            interp = (1.0 - alpha) * start + alpha * end
            self.set_joint_values(interp.tolist())
            time.sleep(0.02)

        self.set_joint_values(full_t)
        return True

    def plan_and_execute_pose(self, pose_xyzrpy: list[float], duration_s: float = 3.0) -> bool:
        """
        Cartesian pose [x,y,z,roll,pitch,yaw] in meters / radians.

        Without MoveIt IK, this uses Jacobian-free numeric IK (rough) for demo.
        """

        if len(pose_xyzrpy) != 6:
            return False
        target_pos = np.array(pose_xyzrpy[:3], dtype=float)
        target_rpy = np.array(pose_xyzrpy[3:], dtype=float)

        def ik_fk(q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            with self._lock:
                g = float(self._joints.gripper_m)
            ee = end_effector_pose_from_resolved_urdf(list(q.tolist()) + [g])
            if ee is not None:
                return ee
            return simple_6dof_forward_kinematics(q.tolist())

        def ik_cost(q: np.ndarray) -> float:
            p, R = ik_fk(q)
            roll, pitch, yaw = rotation_matrix_to_rpy(R)
            e_pos = np.linalg.norm(p - target_pos)
            e_ori = abs(roll - target_rpy[0]) + abs(pitch - target_rpy[1]) + abs(yaw - target_rpy[2])
            return float(e_pos + 0.2 * e_ori)

        q = np.array(self.get_current_joint_values()[:6])
        lr = 0.35
        for _ in range(80):
            if self.is_stop_requested():
                return False
            cost0 = ik_cost(q)
            grad = np.zeros(6)
            eps = 1e-3
            for j in range(6):
                dq = q.copy()
                dq[j] += eps
                grad[j] = (ik_cost(dq) - cost0) / eps
            q -= lr * grad
            q = self._clip_arm_to_limits(q)
            if cost0 < 0.01:
                break

        q = self._clip_arm_to_limits(q)
        return self.plan_and_execute_joints(q.tolist(), duration_s=duration_s)

    def _send_gripper_action(self, open_cmd: bool) -> bool:
        if self._gripper_action_client is None or GripperCommand is None:
            return False
        try:
            if not self._gripper_action_client.wait_for_server(timeout_sec=0.2):
                return False
            goal = GripperCommand.Goal()
            goal.command.position = self._gripper_open_pos if open_cmd else self._gripper_close_pos
            goal.command.max_effort = 10.0
            self._gripper_action_client.send_goal_async(goal)
            return True
        except Exception:
            return False

    def execute_gripper(self, state: str) -> bool:
        if self.is_estop():
            return False

        open_cmd = state.lower() == "open"
        ros_sent = False
        if self._bridge_gripper_cmd_pub is not None and self._publisher_has_subscribers(self._bridge_gripper_cmd_pub):
            msg = String()
            msg.data = "OPEN" if open_cmd else "CLOSE"
            self._bridge_gripper_cmd_pub.publish(msg)
            ros_sent = True
        else:
            ros_sent = self._send_gripper_action(open_cmd)

        line = "GRIPPER:OPEN" if open_cmd else "GRIPPER:CLOSE"
        serial_sent = self._serial.send_line(line)
        return ros_sent or serial_sent

    @property
    def serial_bridge(self) -> SerialArduinoBridge:
        return self._serial
