#!/usr/bin/env python3
"""Pick-and-place orchestrator: scan pose → vision → terminal selection → MoveIt pick → home."""

from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from typing import Any, List, Optional

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Point, Pose, Quaternion, Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from moveit_bridge.dexia_servo_mapping import (
    JOINT_ORDER,
    JOINT_TO_SERVO,
    arm_joints6_to_servo_commands,
    joint_to_deg,
)
from moveit_bridge.eye_in_hand_projection import (
    find_object_by_name,
    project_bbox_to_table,
)


def _rpy_to_quaternion(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


class PickPlaceOrchestrator(Node):
    def __init__(self) -> None:
        super().__init__("pick_place_orchestrator")

        self.declare_parameter("planning_frame", "world")
        self.declare_parameter("arm_group_name", "dexia_arm")
        self.declare_parameter("ee_link", "grasp_frame")
        self.declare_parameter("move_group_action", "/move_action")
        self.declare_parameter("detected_objects_topic", "/detected_objects")
        self.declare_parameter("vision_status_topic", "/vision/status")
        self.declare_parameter("vision_trigger_service", "/trigger_detection")
        self.declare_parameter("gripper_command_topic", "/dexia/command/gripper")
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("fk_service", "/compute_fk")

        self.declare_parameter("scan_pose_joints", [0.0, 0.0, 0.0, 0.0, 1.0471975511965976, 0.0])
        self.declare_parameter("scan_only_joint_5", True)
        self.declare_parameter("home_joints", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("table_height_m", 0.05)
        self.declare_parameter("pick_target_offset_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("camera_fov_h_deg", 60.0)
        self.declare_parameter("camera_fov_v_deg", 45.0)
        self.declare_parameter("camera_offset_xyz", [0.0, 0.0, 0.03])
        self.declare_parameter("camera_offset_rpy", [0.0, 1.5707963267948966, 0.0])
        self.declare_parameter("pre_grasp_height_m", 0.10)
        self.declare_parameter("grasp_depth_m", 0.02)
        self.declare_parameter("lift_height_m", 0.12)
        self.declare_parameter("grasp_orientation_rpy", [3.141592653589793, 0.0, 0.0])

        self.declare_parameter("moveit_vel_scale", 0.25)
        self.declare_parameter("moveit_acc_scale", 0.25)
        self.declare_parameter("moveit_planning_time", 8.0)
        self.declare_parameter("moveit_planning_attempts", 5)
        self.declare_parameter("moveit_pos_tolerance_m", 0.02)
        self.declare_parameter("moveit_use_orientation_constraint", True)

        self.declare_parameter("detection_timeout_sec", 90.0)
        self.declare_parameter("move_group_server_wait_sec", 30.0)
        self.declare_parameter("scan_pose_timeout_sec", 60.0)
        self.declare_parameter("auto_start", True)
        self.declare_parameter("use_trajectory_fallback", True)
        self.declare_parameter("use_direct_joint_fallback", True)
        self.declare_parameter(
            "arm_trajectory_action", "dexia_arm_controller/follow_joint_trajectory"
        )
        self.declare_parameter("joint_command_topic", "/joint_command")
        self.declare_parameter("joint_motion_duration_sec", 4.0)
        self.declare_parameter("direct_motion_settle_sec", 5.0)
        self.declare_parameter("pick_command_topic", "/pick_place/command")
        self.declare_parameter("pick_status_topic", "/pick_place/status")
        self.declare_parameter("use_terminal_input", False)
        self.declare_parameter("command_wait_timeout_sec", 0.0)
        self.declare_parameter("ik_service", "/compute_ik")
        self.declare_parameter("object_match_retry_sec", 20.0)
        self.declare_parameter("place_zone_right", [0.14, -0.10, 0.05])
        self.declare_parameter("place_zone_left", [0.14, 0.10, 0.05])
        self.declare_parameter("place_zone_front", [0.20, 0.0, 0.05])
        self.declare_parameter("place_zone_center", [0.15, 0.0, 0.05])
        self.declare_parameter("place_zone_back", [0.10, 0.0, 0.05])
        self.declare_parameter("place_pre_height_m", 0.10)
        self.declare_parameter("place_drop_height_m", 0.02)
        self.declare_parameter("default_place_zone", "right")
        self.declare_parameter("scan_use_direct_only", True)
        self.declare_parameter("scan_direct_settle_sec", 6.0)
        self.declare_parameter("joint_2_mirror_servo_index", 3)
        self.declare_parameter("joint_2_mirror_invert", False)
        self.declare_parameter("joint_2_mirror_deg_offset", 0.0)
        self.declare_parameter("joint_3_mirror_servo_index", 4)
        self.declare_parameter("joint_3_mirror_invert", False)
        self.declare_parameter("joint_3_mirror_deg_offset", 0.0)

        self._planning_frame = str(self.get_parameter("planning_frame").value)
        self._arm_group = str(self.get_parameter("arm_group_name").value)
        self._ee_link = str(self.get_parameter("ee_link").value)
        self._mg_action = str(self.get_parameter("move_group_action").value)
        self._det_topic = str(self.get_parameter("detected_objects_topic").value)
        self._grip_topic = str(self.get_parameter("gripper_command_topic").value)
        self._js_topic = str(self.get_parameter("joint_states_topic").value)
        self._fk_service = str(self.get_parameter("fk_service").value)
        self._trigger_service = str(self.get_parameter("vision_trigger_service").value)

        self._scan_joints = [float(v) for v in self.get_parameter("scan_pose_joints").value]
        self._home_joints = [float(v) for v in self.get_parameter("home_joints").value]
        self._table_z = float(self.get_parameter("table_height_m").value)
        off = self.get_parameter("pick_target_offset_xyz").value
        self._pick_offset = [float(off[0]), float(off[1]), float(off[2])]
        self._fov_h = float(self.get_parameter("camera_fov_h_deg").value)
        self._fov_v = float(self.get_parameter("camera_fov_v_deg").value)
        cxyz = self.get_parameter("camera_offset_xyz").value
        crpy = self.get_parameter("camera_offset_rpy").value
        self._cam_xyz = [float(cxyz[0]), float(cxyz[1]), float(cxyz[2])]
        self._cam_rpy = [float(crpy[0]), float(crpy[1]), float(crpy[2])]
        self._pre_grasp_h = float(self.get_parameter("pre_grasp_height_m").value)
        self._grasp_depth = float(self.get_parameter("grasp_depth_m").value)
        self._lift_h = float(self.get_parameter("lift_height_m").value)
        gor = self.get_parameter("grasp_orientation_rpy").value
        self._grasp_rpy = [float(gor[0]), float(gor[1]), float(gor[2])]

        self._vel_scale = float(self.get_parameter("moveit_vel_scale").value)
        self._acc_scale = float(self.get_parameter("moveit_acc_scale").value)
        self._plan_time = float(self.get_parameter("moveit_planning_time").value)
        self._plan_attempts = int(self.get_parameter("moveit_planning_attempts").value)
        self._pos_tol = float(self.get_parameter("moveit_pos_tolerance_m").value)
        self._use_ori = bool(self.get_parameter("moveit_use_orientation_constraint").value)
        self._det_timeout = float(self.get_parameter("detection_timeout_sec").value)
        self._mg_wait = float(self.get_parameter("move_group_server_wait_sec").value)
        self._scan_timeout = float(self.get_parameter("scan_pose_timeout_sec").value)
        self._use_traj_fb = bool(self.get_parameter("use_trajectory_fallback").value)
        self._use_direct_fb = bool(self.get_parameter("use_direct_joint_fallback").value)
        self._arm_traj_action = str(self.get_parameter("arm_trajectory_action").value).lstrip("/")
        self._jc_topic = str(self.get_parameter("joint_command_topic").value)
        self._traj_duration = float(self.get_parameter("joint_motion_duration_sec").value)
        self._direct_settle = float(self.get_parameter("direct_motion_settle_sec").value)
        self._pick_cmd_topic = str(self.get_parameter("pick_command_topic").value)
        self._pick_status_topic = str(self.get_parameter("pick_status_topic").value)
        self._use_terminal = bool(self.get_parameter("use_terminal_input").value)
        self._cmd_wait_timeout = float(self.get_parameter("command_wait_timeout_sec").value)
        self._ik_service = str(self.get_parameter("ik_service").value)
        self._object_match_retry = float(self.get_parameter("object_match_retry_sec").value)
        self._place_pre_h = float(self.get_parameter("place_pre_height_m").value)
        self._place_drop_h = float(self.get_parameter("place_drop_height_m").value)
        self._default_place_zone = str(self.get_parameter("default_place_zone").value).strip().lower()

        def _xyz(param: str) -> List[float]:
            v = self.get_parameter(param).value
            return [float(v[0]), float(v[1]), float(v[2])]

        self._place_zones = {
            "right": _xyz("place_zone_right"),
            "left": _xyz("place_zone_left"),
            "front": _xyz("place_zone_front"),
            "center": _xyz("place_zone_center"),
            "back": _xyz("place_zone_back"),
        }
        self._scan_use_direct = bool(self.get_parameter("scan_use_direct_only").value)
        self._scan_only_j5 = bool(self.get_parameter("scan_only_joint_5").value)
        self._scan_direct_settle = float(self.get_parameter("scan_direct_settle_sec").value)
        self._j2_mirror_servo = int(self.get_parameter("joint_2_mirror_servo_index").value)
        self._j2_mirror_invert = bool(self.get_parameter("joint_2_mirror_invert").value)
        self._j2_mirror_off = float(self.get_parameter("joint_2_mirror_deg_offset").value)
        self._j3_mirror_servo = int(self.get_parameter("joint_3_mirror_servo_index").value)
        self._j3_mirror_invert = bool(self.get_parameter("joint_3_mirror_invert").value)
        self._j3_mirror_off = float(self.get_parameter("joint_3_mirror_deg_offset").value)

        self._deg_offsets = {j: 0.0 for j in JOINT_ORDER}
        self._deg_scales = {j: 1.0 for j in JOINT_ORDER}
        for j in JOINT_ORDER:
            p_off = f"calib_deg_offset_{j}"
            p_sc = f"calib_deg_scale_{j}"
            self.declare_parameter(p_off, 0.0)
            self.declare_parameter(p_sc, 1.0)
            self._deg_offsets[j] = float(self.get_parameter(p_off).value)
            self._deg_scales[j] = float(self.get_parameter(p_sc).value)

        self._arm_joint_names = [f"joint_{i}" for i in range(1, 7)]

        # Dexia arm kinematics (from URDF)
        self._shoulder_height = 0.04 + 0.0525  # base_to_j1 + j1_to_j2
        self._L1 = 0.11   # joint_2 → joint_3
        self._L2 = 0.11   # joint_3 → joint_4
        self._L3 = 0.065  # joint_4 → joint_5
        self._L4 = 0.065  # joint_5 → joint_6
        self._L5 = 0.065  # joint_6 → tool0

        self._moveit_healthy = True

        self._lock = threading.Lock()
        self._latest_js: Optional[JointState] = None
        self._detected_objects: List[dict] = []
        self._detection_event = threading.Event()
        self._command_event = threading.Event()
        self._pending_command = ""
        self._cb_group = ReentrantCallbackGroup()

        self._grip_pub = self.create_publisher(String, self._grip_topic, 10)
        self._jc_pub = self.create_publisher(String, self._jc_topic, 10)
        self._status_pub = self.create_publisher(String, self._pick_status_topic, 10)
        self._arm_traj_client: Optional[ActionClient] = None
        self.create_subscription(
            JointState,
            self._js_topic,
            self._on_joint_states,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            self._det_topic,
            self._on_detected_objects,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            self._pick_cmd_topic,
            self._on_pick_command,
            10,
            callback_group=self._cb_group,
        )

        self._fk_client = self.create_client(GetPositionFK, self._fk_service)
        self._ik_client = self.create_client(GetPositionIK, self._ik_service)
        self._trigger_client = self.create_client(Trigger, self._trigger_service)

        mg_candidates = [
            self._mg_action,
            "/move_action",
            "move_action",
            "/move_group/move_action",
        ]
        self._mg_candidates = [c for c in mg_candidates if c]
        self._move_group_client: Optional[ActionClient] = None
        self._active_mg_action = self._mg_candidates[0]

        self._pipeline_thread = threading.Thread(target=self._pipeline_loop, daemon=True)
        if bool(self.get_parameter("auto_start").value):
            self._pipeline_thread.start()

        self.get_logger().info(
            f"Pick-place orchestrator ready | scan joint_5 seul "
            f"={math.degrees(self._scan_joints[4]):.0f}° "
            f"| table_z={self._table_z:.3f}m | commande ROS: {self._pick_cmd_topic}"
        )

    def _publish_status(self, status: str, detail: str = "") -> None:
        msg = String()
        msg.data = json.dumps({"status": status, "detail": detail}, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _on_pick_command(self, msg: String) -> None:
        raw = (msg.data or "").strip()
        if not raw:
            return
        with self._lock:
            self._pending_command = raw
        self._command_event.set()
        self.get_logger().info(f"Commande ROS reçue: {raw!r}")

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            self._latest_js = msg

    def _get_latest_objects(self) -> List[dict]:
        with self._lock:
            return list(self._detected_objects)

    def _objects_summary(self, objects: List[dict]) -> str:
        if not objects:
            return "aucun"
        parts = []
        for i, obj in enumerate(objects, 1):
            name = str(obj.get("name", "?"))
            name_fr = str(obj.get("name_fr", "")).strip()
            if name_fr and name_fr.lower() != name.lower():
                parts.append(f"{i}:{name}({name_fr})")
            else:
                parts.append(f"{i}:{name}")
        return ", ".join(parts)

    def _publish_objects_status(self, objects: List[dict]) -> None:
        summary = self._objects_summary(objects)
        self._publish_status("objects_updated", summary)
        self.get_logger().info(f"Liste detections mise a jour: {summary}")

    def _on_detected_objects(self, msg: String) -> None:
        try:
            data = json.loads(msg.data or "[]")
            if not isinstance(data, list):
                return
            with self._lock:
                self._detected_objects = data
            self._detection_event.set()
            self._publish_objects_status(data)
        except json.JSONDecodeError:
            pass

    def _get_joint_positions(self) -> dict[str, float]:
        with self._lock:
            js = self._latest_js
        out = {n: 0.0 for n in self._arm_joint_names}
        if js is None:
            return out
        for name, pos in zip(js.name, js.position):
            if name in out:
                out[name] = float(pos)
        return out

    def _wait_for_move_group(self) -> bool:
        for action_name in self._mg_candidates:
            if self._move_group_client is None or action_name != self._active_mg_action:
                self._active_mg_action = action_name
                self._move_group_client = ActionClient(
                    self, MoveGroup, self._active_mg_action, callback_group=self._cb_group
                )
            if self._move_group_client.wait_for_server(timeout_sec=self._mg_wait):
                self.get_logger().info(f"MoveGroup action: {self._active_mg_action}")
                return True
        self.get_logger().error("MoveGroup action server not available.")
        return False

    def _wait_future(self, future, timeout_sec: float) -> bool:
        t0 = time.monotonic()
        while rclpy.ok() and not future.done():
            if time.monotonic() - t0 > timeout_sec:
                return False
            time.sleep(0.05)
        return future.done()

    def _move_group_execute(self, req: MotionPlanRequest, timeout_sec: float = 120.0) -> bool:
        if self._move_group_client is None:
            return False
        if not self._moveit_healthy:
            self.get_logger().info("MoveGroup skip (previous failure, using hardware fallback)")
            return False
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options = PlanningOptions()
        goal.planning_options.plan_only = False
        try:
            send_fut = self._move_group_client.send_goal_async(goal)
        except Exception as exc:
            self.get_logger().error(f"MoveGroup send_goal: {exc}")
            self._moveit_healthy = False
            return False
        if not self._wait_future(send_fut, timeout_sec):
            self._moveit_healthy = False
            return False
        try:
            handle = send_fut.result()
        except Exception:
            self._moveit_healthy = False
            return False
        if handle is None or not handle.accepted:
            self._moveit_healthy = False
            return False
        res_fut = handle.get_result_async()
        if not self._wait_future(res_fut, timeout_sec):
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            self._moveit_healthy = False
            return False
        try:
            wrap = res_fut.result()
            res = wrap.result if wrap else None
        except Exception:
            self._moveit_healthy = False
            return False
        if res is None:
            self._moveit_healthy = False
            return False
        ok = int(res.error_code.val) == int(MoveItErrorCodes.SUCCESS)
        if not ok:
            self.get_logger().warning(f"MoveGroup failed error_code={res.error_code.val}")
            self._moveit_healthy = False
        else:
            self._moveit_healthy = True
        return ok

    def _build_joint_request(self, joints6: List[float]) -> MotionPlanRequest:
        c = Constraints()
        tol = 0.06
        for i, name in enumerate(self._arm_joint_names):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(joints6[i])
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name = self._arm_group
        req.num_planning_attempts = max(1, self._plan_attempts)
        req.allowed_planning_time = max(0.5, self._plan_time)
        req.max_velocity_scaling_factor = max(0.05, min(1.0, self._vel_scale))
        req.max_acceleration_scaling_factor = max(0.05, min(1.0, self._acc_scale))
        req.goal_constraints = [c]
        req.start_state = RobotState()
        req.start_state.is_diff = True
        return req

    def _build_pose_request(self, xyz: List[float], rpy: List[float]) -> MotionPlanRequest:
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        rr, rp, ry = float(rpy[0]), float(rpy[1]), float(rpy[2])
        qx, qy, qz, qw = _rpy_to_quaternion(rr, rp, ry)

        header = Header()
        header.frame_id = self._planning_frame

        goal_pose = Pose()
        goal_pose.position = Point(x=x, y=y, z=z)
        goal_pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [max(1e-4, self._pos_tol)]

        region_pose = Pose()
        region_pose.position = goal_pose.position
        region_pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        bv = BoundingVolume()
        bv.primitives = [sphere]
        bv.primitive_poses = [region_pose]

        pc = PositionConstraint()
        pc.header = header
        pc.link_name = self._ee_link
        pc.target_point_offset = Vector3(x=0.0, y=0.0, z=0.0)
        pc.constraint_region = bv
        pc.weight = 1.0

        c = Constraints()
        c.position_constraints = [pc]
        if self._use_ori:
            oc = OrientationConstraint()
            oc.header = header
            oc.link_name = self._ee_link
            oc.orientation = goal_pose.orientation
            ot = 0.25
            oc.absolute_x_axis_tolerance = ot
            oc.absolute_y_axis_tolerance = ot
            oc.absolute_z_axis_tolerance = ot
            oc.weight = 1.0
            c.orientation_constraints = [oc]

        req = MotionPlanRequest()
        req.group_name = self._arm_group
        req.num_planning_attempts = max(1, self._plan_attempts)
        req.allowed_planning_time = max(0.5, self._plan_time)
        req.max_velocity_scaling_factor = max(0.05, min(1.0, self._vel_scale))
        req.max_acceleration_scaling_factor = max(0.05, min(1.0, self._acc_scale))
        req.goal_constraints = [c]
        req.start_state = RobotState()
        req.start_state.is_diff = True
        return req

    def _move_to_joints_trajectory(self, joints6: List[float]) -> bool:
        if self._arm_traj_client is None:
            self._arm_traj_client = ActionClient(
                self,
                FollowJointTrajectory,
                self._arm_traj_action,
                callback_group=self._cb_group,
            )
        if not self._arm_traj_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().warn(f"Action {self._arm_traj_action} unavailable.")
            return False

        traj = JointTrajectory()
        traj.joint_names = list(self._arm_joint_names)
        pt = JointTrajectoryPoint()
        pt.positions = [float(j) for j in joints6]
        dur = max(1.0, self._traj_duration)
        pt.time_from_start = Duration(sec=int(dur), nanosec=int((dur % 1.0) * 1e9))
        traj.points = [pt]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        try:
            send_fut = self._arm_traj_client.send_goal_async(goal)
        except Exception as exc:
            self.get_logger().error(f"Trajectory send_goal: {exc}")
            return False
        if not self._wait_future(send_fut, self._scan_timeout):
            return False
        try:
            handle = send_fut.result()
        except Exception:
            return False
        if handle is None or not handle.accepted:
            return False
        res_fut = handle.get_result_async()
        if not self._wait_future(res_fut, self._scan_timeout + dur):
            return False
        try:
            wrap = res_fut.result()
            res = wrap.result if wrap else None
        except Exception:
            return False
        if res is None:
            return False
        ok = int(res.error_code) == 0
        if ok:
            self.get_logger().info("Trajectory action OK (bras reel).")
        return ok

    def _servo_commands_for_joints6(self, joints6: List[float]) -> list[tuple[int, float]]:
        return arm_joints6_to_servo_commands(
            joints6,
            tuple(self._arm_joint_names),
            deg_offsets=self._deg_offsets,
            deg_scales=self._deg_scales,
            joint_2_mirror_servo=self._j2_mirror_servo,
            joint_2_mirror_invert=self._j2_mirror_invert,
            joint_2_mirror_deg_offset=self._j2_mirror_off,
            joint_3_mirror_servo=self._j3_mirror_servo,
            joint_3_mirror_invert=self._j3_mirror_invert,
            joint_3_mirror_deg_offset=self._j3_mirror_off,
        )

    def _move_to_joints_direct(self, joints6: List[float]) -> bool:
        cmds = self._servo_commands_for_joints6(joints6)
        self.get_logger().info(
            "Direct /joint_command → "
            f"{[round(math.degrees(j), 1) for j in joints6]} deg URDF | "
            f"servos={cmds}"
        )
        for servo, deg in cmds:
            msg = String()
            msg.data = f"{servo} {deg:.1f}"
            self._jc_pub.publish(msg)
            time.sleep(0.05)
        time.sleep(max(1.0, self._direct_settle))
        self.get_logger().info("Direct joint command sent.")
        return True

    def _move_single_joint_direct(self, joint_name: str, rad: float) -> bool:
        """Envoie une seule commande servo — évite de bouger tout le bras au scan."""
        if joint_name not in JOINT_TO_SERVO:
            return False
        deg = joint_to_deg(
            float(rad),
            joint_name,
            deg_offsets=self._deg_offsets,
            deg_scales=self._deg_scales,
        )
        servo = JOINT_TO_SERVO[joint_name]
        self.get_logger().info(
            f"Servo unique {joint_name} → {math.degrees(rad):.1f}° URDF "
            f"(servo {servo} @ {deg:.1f}°)"
        )
        msg = String()
        msg.data = f"{servo} {deg:.1f}"
        self._jc_pub.publish(msg)
        time.sleep(max(1.5, self._scan_direct_settle))
        return True

    def _move_to_scan_pose(self) -> bool:
        j5_rad = float(self._scan_joints[4])
        j5_deg = math.degrees(j5_rad)
        if self._scan_only_j5:
            self.get_logger().info(
                f"Scan pose: joint_5 seulement → {j5_deg:.0f}° "
                "(autres joints inchangés)"
            )
            if self._scan_use_direct:
                return self._move_single_joint_direct("joint_5", j5_rad)
            joints6 = list(self._home_joints)
            joints6[4] = j5_rad
            return self._move_to_joints(joints6)

        self.get_logger().info(
            f"Scan pose: joints URDF deg="
            f"{[round(math.degrees(j), 1) for j in self._scan_joints]} "
            f"(joint_5={j5_deg:.0f}°)"
        )
        if self._scan_use_direct:
            ok = self._move_to_joints_direct(self._scan_joints)
            time.sleep(max(0.5, self._scan_direct_settle - self._direct_settle))
            return ok
        return self._move_to_joints(self._scan_joints)

    def _move_to_joints_hardware(self, joints6: List[float]) -> bool:
        """Try hardware fallbacks only (trajectory action, then direct servo)."""
        if self._use_traj_fb and self._move_to_joints_trajectory(joints6):
            return True
        if self._use_direct_fb and self._move_to_joints_direct(joints6):
            return True
        return False

    def _move_to_joints(self, joints6: List[float]) -> bool:
        self.get_logger().info(
            f"Move joints → {[round(math.degrees(j), 1) for j in joints6]} deg"
        )
        if self._move_group_execute(self._build_joint_request(joints6), min(15.0, self._scan_timeout)):
            return True
        self.get_logger().warn("MoveGroup failed — trying hardware fallbacks.")
        return self._move_to_joints_hardware(joints6)

    def _pose_from_xyz_rpy(self, xyz: List[float], rpy: List[float]) -> Pose:
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        rr, rp, ry = float(rpy[0]), float(rpy[1]), float(rpy[2])
        qx, qy, qz, qw = _rpy_to_quaternion(rr, rp, ry)
        pose = Pose()
        pose.position = Point(x=x, y=y, z=z)
        pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        return pose

    def _solve_ik_joints(self, xyz: List[float], rpy: List[float]) -> Optional[List[float]]:
        if not self._ik_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f"Service IK indisponible: {self._ik_service}")
            return None

        joints = self._get_joint_positions()
        pose = self._pose_from_xyz_rpy(xyz, rpy)
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._arm_group
        req.ik_request.ik_link_name = self._ee_link
        req.ik_request.avoid_collisions = False
        req.ik_request.pose_stamped.header.frame_id = self._planning_frame
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.timeout = Duration(sec=2, nanosec=0)
        req.ik_request.robot_state.joint_state.name = list(joints.keys())
        req.ik_request.robot_state.joint_state.position = [
            joints[n] for n in req.ik_request.robot_state.joint_state.name
        ]

        fut = self._ik_client.call_async(req)
        if not self._wait_future(fut, 8.0):
            self.get_logger().warn("Timeout service IK.")
            return None
        try:
            res = fut.result()
        except Exception as exc:
            self.get_logger().warn(f"IK call failed: {exc}")
            return None
        if res is None or int(res.error_code.val) != int(MoveItErrorCodes.SUCCESS):
            code = int(res.error_code.val) if res is not None else -1
            self.get_logger().warn(f"IK echec error_code={code}")
            return None

        name_to_pos = {n: float(p) for n, p in zip(res.solution.joint_state.name, res.solution.joint_state.position)}
        try:
            joints6 = [name_to_pos[n] for n in self._arm_joint_names]
        except KeyError as exc:
            self.get_logger().warn(f"IK solution incomplete: {exc}")
            return None
        self.get_logger().info(
            "IK OK → joints "
            f"{[round(math.degrees(j), 1) for j in joints6]} deg"
        )
        return joints6

    def _solve_ik_joints_free(self, xyz: List[float]) -> Optional[List[float]]:
        """IK call without any orientation constraint (position only)."""
        if not self._ik_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn(f"Service IK indisponible: {self._ik_service}")
            return None

        joints = self._get_joint_positions()
        # Use identity orientation (let the solver pick whatever works)
        pose = Pose()
        pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._arm_group
        req.ik_request.ik_link_name = self._ee_link
        req.ik_request.avoid_collisions = False
        req.ik_request.pose_stamped.header.frame_id = self._planning_frame
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.timeout = Duration(sec=3, nanosec=0)
        req.ik_request.robot_state.joint_state.name = list(joints.keys())
        req.ik_request.robot_state.joint_state.position = [
            joints[n] for n in req.ik_request.robot_state.joint_state.name
        ]

        fut = self._ik_client.call_async(req)
        if not self._wait_future(fut, 8.0):
            self.get_logger().warn("Timeout IK libre.")
            return None
        try:
            res = fut.result()
        except Exception as exc:
            self.get_logger().warn(f"IK libre failed: {exc}")
            return None
        if res is None or int(res.error_code.val) != int(MoveItErrorCodes.SUCCESS):
            code = int(res.error_code.val) if res is not None else -1
            self.get_logger().warn(f"IK libre echec error_code={code}")
            return None

        name_to_pos = {n: float(p) for n, p in zip(res.solution.joint_state.name, res.solution.joint_state.position)}
        try:
            joints6 = [name_to_pos[n] for n in self._arm_joint_names]
        except KeyError as exc:
            self.get_logger().warn(f"IK libre solution incomplete: {exc}")
            return None
        self.get_logger().info(
            "IK libre OK → joints "
            f"{[round(math.degrees(j), 1) for j in joints6]} deg"
        )
        return joints6

    def _geometric_ik(self, xyz: List[float]) -> Optional[List[float]]:
        """Simple 2R planar IK for the Dexia arm (approximate, ignores wrist orientation).

        Returns 6 joint angles [j1..j6] or None if unreachable.
        """
        tx, ty, tz = float(xyz[0]), float(xyz[1]), float(xyz[2])

        # Joint_1: base rotation around Z to face the target
        j1 = math.atan2(ty, tx)
        j1 = max(-math.pi / 2, min(math.pi / 2, j1))

        # Wrist length (joint_4 → tool0): set wrist to point downward
        wrist_len = self._L3 + self._L4 + self._L5  # 0.195m

        # The 2R problem operates in the sagittal plane after j1 rotation
        r = math.sqrt(tx * tx + ty * ty)
        # Account for wrist pointing down: the 2R target is above the final target
        z_wrist = tz + wrist_len - self._shoulder_height
        r_wrist = r

        d_sq = r_wrist * r_wrist + z_wrist * z_wrist
        d = math.sqrt(d_sq)

        L1, L2 = self._L1, self._L2
        max_reach = L1 + L2
        min_reach = abs(L1 - L2)

        if d > max_reach * 0.98 or d < min_reach:
            self.get_logger().warn(
                f"Geometric IK: target distance {d:.3f}m hors de portee "
                f"[{min_reach:.3f}, {max_reach:.3f}]"
            )
            # Clamp to max reach
            if d > max_reach * 0.98:
                scale = (max_reach * 0.95) / d
                r_wrist *= scale
                z_wrist *= scale
                d = math.sqrt(r_wrist * r_wrist + z_wrist * z_wrist)
            else:
                return None

        # 2R planar inverse kinematics
        cos_j3 = (d_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
        cos_j3 = max(-1.0, min(1.0, cos_j3))
        j3 = -math.acos(cos_j3)  # elbow-up for reaching down

        alpha = math.atan2(z_wrist, r_wrist)
        beta = math.atan2(L2 * math.sin(j3), L1 + L2 * math.cos(j3))
        j2 = alpha - beta

        # Wrist joints: make the tool point roughly downward
        # The accumulated pitch from j2+j3 determines current arm angle
        arm_angle = j2 + j3
        # joint_4 compensates to point wrist down (perpendicular to table)
        j4 = -math.pi / 2.0 - arm_angle
        j5 = 0.0  # no wrist roll
        j6 = 0.0  # no wrist yaw

        joints = [j1, j2, j3, j4, j5, j6]

        # Clamp all joints to ±90° (servo limits)
        limit = math.pi / 2.0
        for i in range(6):
            joints[i] = max(-limit, min(limit, joints[i]))

        self.get_logger().info(
            "Geometric IK → "
            f"{[round(math.degrees(j), 1) for j in joints]} deg"
        )
        return joints

    def _move_to_pose(self, xyz: List[float], rpy: Optional[List[float]] = None) -> bool:
        rpy_use = rpy if rpy is not None else self._grasp_rpy
        self.get_logger().info(f"Plan pose → xyz={[round(v, 3) for v in xyz]}")
        self._publish_status("planning_pose", f"{xyz[0]:.3f},{xyz[1]:.3f},{xyz[2]:.3f}")

        # --- Attempt 1: MoveGroup cartesian planning ---
        if self._move_group_execute(self._build_pose_request(xyz, rpy_use), timeout_sec=15.0):
            self.get_logger().info("MoveGroup pose OK")
            self._publish_status("moveit_pose_ok", "")
            return True
        self.get_logger().warn("MoveGroup pose failed — trying IK fallback")

        # --- Attempt 2: IK with full orientation → hardware ---
        self._publish_status("moveit_pose_failed", "trying_ik")
        joints6 = self._solve_ik_joints(xyz, rpy_use)
        if joints6 is not None:
            self.get_logger().info("IK avec orientation OK — envoi hardware")
            if self._move_to_joints_hardware(joints6):
                self._publish_status("ik_pose_ok", "")
                return True

        # --- Attempt 3: IK without orientation constraint → hardware ---
        self.get_logger().warn("IK avec orientation echec — essai IK libre")
        self._publish_status("ik_retry", "no_orientation")
        joints6_free = self._solve_ik_joints_free(xyz)
        if joints6_free is not None:
            self.get_logger().info("IK libre OK — envoi hardware")
            if self._move_to_joints_hardware(joints6_free):
                self._publish_status("ik_free_ok", "")
                return True

        # --- Attempt 4: Simple geometric IK → direct servo ---
        self.get_logger().warn("IK libre echec — fallback geometrique")
        self._publish_status("geometric_ik", "")
        geo_joints = self._geometric_ik(xyz)
        if geo_joints is not None:
            self.get_logger().info("Geometric IK → envoi direct servos")
            self._move_to_joints_direct(geo_joints)
            self._publish_status("geometric_ok", "")
            return True

        self.get_logger().error("Echec total du mouvement vers la pose cible")
        self._publish_status("error", "pose_move_failed")
        return False

    def _gripper(self, cmd: str) -> None:
        msg = String()
        msg.data = cmd
        self._grip_pub.publish(msg)
        self.get_logger().info(f"Gripper: {cmd}")
        self._publish_status("gripper", cmd)
        time.sleep(0.8)

    def _fk_grasp_pose(self) -> Optional[Pose]:
        if not self._fk_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("FK service not available.")
            return None
        joints = self._get_joint_positions()
        req = GetPositionFK.Request()
        req.header.frame_id = self._planning_frame
        req.fk_link_names = [self._ee_link]
        req.robot_state.joint_state.name = list(joints.keys())
        req.robot_state.joint_state.position = [joints[n] for n in joints]

        fut = self._fk_client.call_async(req)
        if not self._wait_future(fut, 5.0):
            return None
        try:
            res = fut.result()
        except Exception:
            return None
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        if not res.pose_stamped:
            return None
        return res.pose_stamped[0].pose

    def _trigger_vision(self) -> bool:
        if not self._trigger_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn(
                f"Service {self._trigger_service} unavailable — waiting for periodic detection."
            )
            return False
        self._detection_event.clear()
        fut = self._trigger_client.call_async(Trigger.Request())
        if not self._wait_future(fut, 10.0):
            return False
        try:
            res = fut.result()
        except Exception:
            return False
        if res is None or not res.success:
            self.get_logger().warn(f"Trigger detection: {getattr(res, 'message', 'failed')}")
            return False
        return True

    def _wait_detection(self) -> List[dict]:
        self.get_logger().info("Waiting for object detections...")
        if self._detection_event.wait(timeout=self._det_timeout):
            with self._lock:
                return list(self._detected_objects)
        with self._lock:
            return list(self._detected_objects)

    _PLACE_ZONE_ALIASES = {
        "right": "right",
        "droite": "right",
        "a droite": "right",
        "à droite": "right",
        "left": "left",
        "gauche": "left",
        "a gauche": "left",
        "à gauche": "left",
        "front": "front",
        "devant": "front",
        "avant": "front",
        "center": "center",
        "centre": "center",
        "milieu": "center",
        "back": "back",
        "derriere": "back",
        "derrière": "back",
        "arriere": "back",
        "arrière": "back",
    }

    def _normalize_place_zone(self, zone: str) -> str:
        z = zone.strip().lower()
        z = z.replace("'", "'")
        if z in self._PLACE_ZONE_ALIASES:
            return self._PLACE_ZONE_ALIASES[z]
        for alias, canon in self._PLACE_ZONE_ALIASES.items():
            if alias in z or z in alias:
                return canon
        if z in self._place_zones:
            return z
        return self._default_place_zone

    def _resolve_place_xyz(self, zone: str) -> List[float]:
        canon = self._normalize_place_zone(zone)
        xyz = self._place_zones.get(canon)
        if xyz is None:
            self.get_logger().warn(
                f"Zone {zone!r} inconnue — repli sur {self._default_place_zone!r}"
            )
            canon = self._default_place_zone
            xyz = self._place_zones[canon]
        self.get_logger().info(
            f"Zone depose '{canon}': x={xyz[0]:.3f} y={xyz[1]:.3f} z={xyz[2]:.3f}"
        )
        return list(xyz)

    @staticmethod
    def _parse_pick_command_text(raw: str) -> str:
        s = raw.strip()
        low = s.lower()
        for prefix in (
            "prend l'objet ",
            "prend l objet ",
            "prend l' ",
            "prend ",
            "prendre ",
            "pick ",
            "attrape ",
            "attraper ",
        ):
            if low.startswith(prefix):
                return s[len(prefix) :].strip()
        return s

    def _parse_pick_place_command(self, raw: str) -> tuple[Optional[str], Optional[str]]:
        """Retourne (nom_objet, zone) ou (None, None) si pick simple sans zone."""
        s = raw.strip()
        if not s:
            return None, None

        if s.startswith("{"):
            try:
                data = json.loads(s)
                if isinstance(data, dict):
                    obj = data.get("object") or data.get("name") or data.get("objet")
                    zone = data.get("place") or data.get("zone") or data.get("destination")
                    if obj:
                        z = (
                            self._normalize_place_zone(str(zone))
                            if zone
                            else self._default_place_zone
                        )
                        return str(obj).strip(), z
            except json.JSONDecodeError:
                pass

        if "@" in s:
            obj_part, zone_part = s.split("@", 1)
            obj = self._parse_pick_command_text(obj_part.strip())
            zone = self._normalize_place_zone(zone_part.strip())
            if obj:
                return obj, zone

        low = s.lower()
        zone_found: Optional[str] = None
        for alias, canon in self._PLACE_ZONE_ALIASES.items():
            if alias in low and len(alias) >= 4:
                zone_found = canon
                break

        if zone_found and ("mets" in low or "met " in low or "place" in low or "depose" in low):
            obj = s
            for sep in (" et mets", " et met", " puis mets", " puis met"):
                if sep in low:
                    obj = s[: low.index(sep)].strip()
                    break
            obj = self._parse_pick_command_text(obj)
            if obj:
                return obj, zone_found

        return None, None

    def _log_objects_list(self, objects: List[dict]) -> None:
        if not objects:
            self.get_logger().warn("Aucun objet detecte.")
            self._publish_status("no_objects", "relancez detect ou verifiez la camera")
            return
        lines = ["=== Objets detectes ==="]
        for i, obj in enumerate(objects, 1):
            name = obj.get("name", "?")
            name_fr = obj.get("name_fr", "")
            conf = obj.get("confidence", 0)
            label = str(name)
            if name_fr:
                label += f" ({name_fr})"
            lines.append(f"  [{i}] {label}  conf={conf:.0%}")
        lines.append(
            f"Envoyer: ros2 topic pub -1 {self._pick_cmd_topic} std_msgs/msg/String "
            '\'{{"data": "marqueur@right"}}\'  ou JSON pick+place'
        )
        lines.append('Autres: "detect" | "home" | "quit"')
        for line in lines:
            self.get_logger().info(line)
        self._publish_status(
            "waiting_command",
            json.dumps(objects, ensure_ascii=False)[:500],
        )

    def _resolve_object_choice(self, objects: List[dict], choice: str) -> Optional[dict]:
        c = self._parse_pick_command_text(choice)
        if not c:
            return None
        if c.lower() in ("q", "quit", "exit", "stop"):
            return None
        if c.isdigit():
            idx = int(c) - 1
            if 0 <= idx < len(objects):
                return objects[idx]
            self.get_logger().warn(f"Index hors liste ({len(objects)} objets): {c}")
            return None
        found = find_object_by_name(objects, c)
        return found

    _SYNTHETIC_OBJECT_BBOX = {
        # nom_normalise -> (x_min, y_min, x_max, y_max) en % image (640x480)
        # estimes a partir de la disposition typique sur la table workspace
        "marqueur":      (5.0,  55.0, 25.0, 78.0),
        "stylo":         (5.0,  55.0, 25.0, 78.0),
        "feutre":        (5.0,  55.0, 25.0, 78.0),
        "crayon":        (5.0,  55.0, 25.0, 78.0),
        "telecommande":  (20.0, 45.0, 55.0, 90.0),
        "remote":        (20.0, 45.0, 55.0, 90.0),
        "thermometre":   (30.0, 55.0, 50.0, 85.0),
        "balle":         (50.0, 40.0, 75.0, 80.0),
        "ball":          (50.0, 40.0, 75.0, 80.0),
        "jouet":         (50.0, 40.0, 75.0, 80.0),
        "cle":           (70.0, 50.0, 90.0, 80.0),
        "cles":          (70.0, 50.0, 90.0, 80.0),
        "key":           (70.0, 50.0, 90.0, 80.0),
        "keys":          (70.0, 50.0, 90.0, 80.0),
        "bouteille":     (40.0, 20.0, 60.0, 80.0),
        "bottle":        (40.0, 20.0, 60.0, 80.0),
        "tasse":         (40.0, 40.0, 65.0, 75.0),
        "cup":           (40.0, 40.0, 65.0, 75.0),
        "mug":           (40.0, 40.0, 65.0, 75.0),
        "boite":         (35.0, 35.0, 70.0, 75.0),
        "box":           (35.0, 35.0, 70.0, 75.0),
        "carton":        (35.0, 35.0, 70.0, 75.0),
        "telephone":     (30.0, 35.0, 60.0, 70.0),
        "phone":         (30.0, 35.0, 60.0, 70.0),
        "livre":         (25.0, 30.0, 65.0, 70.0),
        "book":          (25.0, 30.0, 65.0, 70.0),
    }

    @staticmethod
    def _strip_accents(text: str) -> str:
        import unicodedata

        s = unicodedata.normalize("NFD", text.lower())
        return "".join(c for c in s if unicodedata.category(c) != "Mn")

    def _synthetic_object_for_command(self, choice: str) -> Optional[dict]:
        """Pas de detection Gemini -> objet synthetique a partir d'un catalogue local."""
        c = self._parse_pick_command_text(choice).strip()
        if not c:
            return None
        norm = self._strip_accents(c)
        if len(norm) > 3 and norm.endswith("s") and not norm.endswith("ss"):
            norm = norm[:-1]

        bbox = self._SYNTHETIC_OBJECT_BBOX.get(norm)
        if bbox is None:
            # Centre image generique
            bbox = (35.0, 35.0, 65.0, 65.0)

        self.get_logger().warn(
            f"Pas de detection Gemini — synthetic '{c}' bbox={bbox}"
        )
        self._publish_status("synthetic_object", c)
        return {
            "name": c,
            "name_fr": c,
            "confidence": 0.5,
            "x_min": bbox[0],
            "y_min": bbox[1],
            "x_max": bbox[2],
            "y_max": bbox[3],
            "synthetic": True,
        }

    def _resolve_object_with_retry(self, choice: str) -> Optional[dict]:
        """Cherche l'objet dans la liste la plus récente; attend une nouvelle détection si besoin."""
        deadline = time.monotonic() + max(1.0, self._object_match_retry)
        attempt = 0
        while rclpy.ok() and time.monotonic() < deadline:
            attempt += 1
            objects = self._get_latest_objects()
            found = self._resolve_object_choice(objects, choice)
            if found is not None:
                label = str(found.get("name", "?"))
                name_fr = str(found.get("name_fr", "")).strip()
                if name_fr:
                    label = f"{label} ({name_fr})"
                self.get_logger().info(
                    f"Objet trouve: {label} (tentative {attempt}, "
                    f"liste=[{self._objects_summary(objects)}])"
                )
                self._publish_status("object_found", label)
                return found

            self.get_logger().warn(
                f"Objet {choice!r} introuvable dans [{self._objects_summary(objects)}] "
                f"— attente nouvelle detection ({attempt})..."
            )
            self._publish_status("object_not_found", choice)

            if not objects:
                synth = self._synthetic_object_for_command(choice)
                if synth is not None:
                    return synth

            self._trigger_vision()
            self._detection_event.clear()
            self._detection_event.wait(timeout=min(3.0, deadline - time.monotonic()))

        self.get_logger().error(
            f"Objet {choice!r} introuvable apres {self._object_match_retry:.0f}s. "
            f"Derniere liste: [{self._objects_summary(self._get_latest_objects())}]"
        )
        self._publish_status("error", f"objet_introuvable:{choice}")
        return None

    def _consume_pending_command(self) -> str:
        """Return and clear any pending command (thread-safe)."""
        with self._lock:
            cmd = self._pending_command
            self._pending_command = ""
        self._command_event.clear()
        return cmd

    def _wait_ros_pick_command(self) -> tuple[str, Optional[dict], str]:
        """Attend une commande ROS. Retourne (action, objet|None, commande_brute)."""

        # Check if a command arrived while we were busy (don't lose it!)
        early_cmd = self._consume_pending_command()
        if early_cmd:
            self.get_logger().info(
                f"Commande ROS en attente trouvee: {early_cmd!r}"
            )
            return self._dispatch_command(early_cmd)

        objects = self._get_latest_objects()
        self._log_objects_list(objects)
        self.get_logger().info(
            f"En attente sur {self._pick_cmd_topic} "
            f'(ex: ros2 topic pub -1 {self._pick_cmd_topic} std_msgs/msg/String '
            '\'{{"data": "marqueur"}}\')'
        )

        deadline = None
        if self._cmd_wait_timeout > 0.0:
            deadline = time.monotonic() + self._cmd_wait_timeout

        while rclpy.ok():
            timeout = 0.3
            if deadline is not None:
                remain = deadline - time.monotonic()
                if remain <= 0.0:
                    return ("timeout", None, "")
                timeout = min(timeout, remain)

            if not self._command_event.wait(timeout=timeout):
                continue
            cmd = self._consume_pending_command()
            if not cmd:
                continue
            return self._dispatch_command(cmd)

        return ("quit", None, "")

    def _dispatch_command(self, cmd: str) -> tuple[str, Optional[dict], str]:
        """Parse a raw command string and resolve into an action tuple."""
        self.get_logger().info(f"Commande ROS recue: {cmd!r}")
        self._publish_status("command_received", cmd)

        low = cmd.lower().strip()
        if low in ("detect", "vision", "refresh", "redetect"):
            return ("detect", None, cmd)
        if low in ("home", "maison"):
            return ("home", None, cmd)
        if low in ("q", "quit", "exit", "stop"):
            return ("quit", None, cmd)
        if low in ("test", "demo"):
            return ("test_pick", None, cmd)

        obj_name, place_zone = self._parse_pick_place_command(cmd)
        if obj_name and place_zone:
            selected = self._resolve_object_with_retry(obj_name)
            if selected is None:
                selected = self._synthetic_object_for_command(obj_name)
            payload = {"object": selected, "place_zone": place_zone}
            return ("pick_place", payload, cmd)

        selected = self._resolve_object_with_retry(cmd)
        if selected is None:
            selected = self._synthetic_object_for_command(cmd)
        return ("pick", selected, cmd)

    def _refresh_detections(self, max_wait: float = 10.0) -> List[dict]:
        """Trigger vision and wait briefly. Returns whatever detections are available."""
        self._detection_event.clear()
        self._trigger_vision()
        self._detection_event.wait(timeout=max_wait)
        return self._get_latest_objects()

    def _test_pick_xyz(self) -> List[float]:
        """Return a test pick position in front of the robot for testing without vision."""
        x = 0.15
        y = 0.0
        z = self._table_z
        self.get_logger().info(
            f"TEST PICK: position fixe x={x:.3f} y={y:.3f} z={z:.3f}"
        )
        return [x, y, z]

    def _bbox_workspace_fallback(self, obj: dict) -> List[float]:
        """Mappe le centre bbox (% image) vers un point reachable du workspace Dexia.

        - Y image (0=haut, 100=bas)  -> X world (0.08..0.22 m, proche -> loin)
        - X image (0=gauche, 100=droite) -> Y world (+0.12..-0.12 m)
        Utilise quand la projection rayon-table echoue (camera mal orientee en scan pose).
        """
        cx = (float(obj.get("x_min", 0.0)) + float(obj.get("x_max", 100.0))) * 0.5
        cy = (float(obj.get("y_min", 0.0)) + float(obj.get("y_max", 100.0))) * 0.5
        cx = max(0.0, min(100.0, cx))
        cy = max(0.0, min(100.0, cy))

        x = 0.08 + (cy / 100.0) * 0.14
        y = 0.12 - (cx / 100.0) * 0.24
        z = self._table_z
        return [x, y, z]

    def _compute_pick_xyz(self, obj: dict) -> Optional[List[float]]:
        grasp_pose = self._fk_grasp_pose()
        pt = None
        if grasp_pose is None:
            self.get_logger().warn("FK grasp_frame indisponible — fallback bbox-only.")
        else:
            pt = project_bbox_to_table(
                obj,
                grasp_pose,
                table_height_m=self._table_z,
                fov_h_deg=self._fov_h,
                fov_v_deg=self._fov_v,
                camera_offset_xyz=self._cam_xyz,
                camera_offset_rpy=self._cam_rpy,
                target_offset_xyz=self._pick_offset,
            )

        if pt is None:
            fb = self._bbox_workspace_fallback(obj)
            self.get_logger().warn(
                "Projection 3D rayon-table impossible — fallback bbox->workspace : "
                f"x={fb[0]:.3f} y={fb[1]:.3f} z={fb[2]:.3f}"
            )
            self._publish_status("projection_fallback", f"{fb[0]:.3f},{fb[1]:.3f},{fb[2]:.3f}")
            return fb

        self.get_logger().info(f"Projection 3D: x={pt[0]:.3f} y={pt[1]:.3f} z={pt[2]:.3f}")
        self._publish_status("projection_3d", f"{pt[0]:.3f},{pt[1]:.3f},{pt[2]:.3f}")
        return [pt[0], pt[1], pt[2]]

    def _execute_pick_sequence(self, pick_xyz: List[float]) -> bool:
        x, y, z = pick_xyz
        pre = [x, y, z + self._pre_grasp_h]
        grasp = [x, y, z + self._grasp_depth]
        lift = [x, y, z + self._lift_h]

        self._gripper("open")
        if not self._move_to_pose(pre):
            return False
        if not self._move_to_pose(grasp):
            return False
        self._gripper("close")
        time.sleep(0.5)
        if not self._move_to_pose(lift):
            return False
        return True

    def _execute_place_sequence(self, place_xyz: List[float]) -> bool:
        x, y, z = place_xyz
        pre = [x, y, z + self._place_pre_h]
        drop = [x, y, z + self._place_drop_h]

        if not self._move_to_pose(pre):
            return False
        if not self._move_to_pose(drop):
            return False
        self._gripper("open")
        time.sleep(0.4)
        if not self._move_to_pose(pre):
            return False
        return True

    def _run_pick_place_for_object(self, selected: dict, place_zone: str) -> None:
        name = str(selected.get("name", "?"))
        zone = self._normalize_place_zone(place_zone)
        self.get_logger().info(f"=== Pick + place: {name} -> {zone} ===")
        self._publish_status("picking", f"{name}@{zone}")

        pick_xyz = self._compute_pick_xyz(selected)
        if pick_xyz is None:
            self._publish_status("error", "projection_failed")
            self._move_to_joints(self._home_joints)
            return

        if not self._execute_pick_sequence(pick_xyz):
            self.get_logger().error("Pick sequence failed.")
            self._publish_status("error", "pick_failed")
            self._gripper("open")
            self._move_to_joints(self._home_joints)
            return

        self._publish_status("placing", zone)
        place_xyz = self._resolve_place_xyz(zone)
        if self._execute_place_sequence(place_xyz):
            self.get_logger().info(f"Place completed in zone '{zone}'.")
            self._publish_status(
                "done",
                json.dumps({"object": name, "place": zone}, ensure_ascii=False),
            )
        else:
            self.get_logger().error("Place sequence failed.")
            self._publish_status("error", "place_failed")

        self.get_logger().info("=== Retour home ===")
        self._gripper("open")
        self._move_to_joints(self._home_joints)
        self._publish_status("home", "")

    def _run_pick_for_object(self, selected: dict) -> None:
        name = str(selected.get("name", "?"))
        self.get_logger().info(f"=== Pick: {name} ===")
        self._publish_status("picking", name)

        self.get_logger().info("=== Projection 3D ===")
        pick_xyz = self._compute_pick_xyz(selected)
        if pick_xyz is None:
            self._publish_status("error", "projection_failed")
            self._move_to_joints(self._home_joints)
            return

        self.get_logger().info("=== Pick and place ===")
        if self._execute_pick_sequence(pick_xyz):
            self.get_logger().info("Pick sequence completed.")
            self._publish_status("done", str(selected.get("name", "")))
        else:
            self.get_logger().error("Pick sequence failed.")
            self._publish_status("error", "pick_failed")

        self.get_logger().info("=== Retour home ===")
        self._gripper("open")
        self._move_to_joints(self._home_joints)
        self._publish_status("home", "")

    def _pipeline_loop(self) -> None:
        time.sleep(1.0)
        self._wait_for_move_group()

        self.get_logger().info("=== Phase 1: scan pose (joint_5 +60° seulement) ===")
        if not self._move_to_scan_pose():
            self.get_logger().error("Failed to reach scan pose.")
            return
        time.sleep(1.0)

        self.get_logger().info("=== Phase 2: vision detection (max 18s) ===")
        objects = self._refresh_detections(max_wait=18.0)
        if not objects:
            self.get_logger().warn(
                "Aucune detection Gemini disponible. "
                'Envoyez "test" pour un pick de test, ou attendez une detection.'
            )

        while rclpy.ok():
            self.get_logger().info("=== Phase 3: attente commande ROS ===")
            action, selected, _cmd = self._wait_ros_pick_command()

            if action == "quit":
                self.get_logger().info("Arret demande.")
                break
            if action == "home":
                self._move_to_joints(self._home_joints)
                continue
            if action == "detect":
                self._refresh_detections(max_wait=15.0)
                continue
            if action == "timeout":
                continue
            if action == "test_pick":
                self.get_logger().info("=== TEST PICK (sans vision) ===")
                pick_xyz = self._test_pick_xyz()
                self._publish_status("test_pick", f"{pick_xyz}")
                if self._execute_pick_sequence(pick_xyz):
                    self._publish_status("done", "test_pick")
                else:
                    self._publish_status("error", "test_pick_failed")
                self._gripper("open")
                self._move_to_joints(self._home_joints)
                continue
            if action == "pick_place":
                if not isinstance(selected, dict):
                    self.get_logger().warn("Commande pick_place invalide.")
                    continue
                obj = selected.get("object")
                zone = selected.get("place_zone", self._default_place_zone)
                if obj is None:
                    self.get_logger().warn("Objet pick_place introuvable.")
                    continue
                self._run_pick_place_for_object(obj, str(zone))
                self.get_logger().info("Pret pour une nouvelle commande ROS.")
                self._trigger_vision()
                continue

            if selected is None:
                self.get_logger().warn(
                    "Objet non trouve. "
                    'Envoyez "test" pour un pick de test sans vision.'
                )
                continue

            self._run_pick_for_object(selected)
            self.get_logger().info("Pret pour une nouvelle commande ROS.")
            self._trigger_vision()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceOrchestrator()
    execu = MultiThreadedExecutor(num_threads=6)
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
