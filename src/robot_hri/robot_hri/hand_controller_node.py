#!/usr/bin/env python3
"""FSM gestes + mapping main → pose monde + IK MoveIt → /dexia/command/joints."""

from __future__ import annotations

import enum
import math
import time
from typing import List, Optional

import rclpy
import rclpy.time
import tf2_ros
from builtin_interfaces.msg import Duration as BuiltinDuration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import GetPositionIK
from rclpy.duration import Duration as RclDuration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class TrackState(enum.Enum):
    IDLE = 0
    CALIBRATING = 1  # thumb up held
    TRACKING = 2
    PAUSED = 3  # thumb up held while tracking
    SHUTDOWN = 4


class HandControllerNode(Node):
    def __init__(self) -> None:
        super().__init__('hand_controller_node')

        self.declare_parameter('auto_start_tracking', True)
        self.declare_parameter('pose_topic', '/hand/pose')
        self.declare_parameter('gesture_topic', '/hand/gesture')
        self.declare_parameter('target_frame_id', 'world')
        self.declare_parameter('ik_link_name', 'grasp_frame')
        self.declare_parameter('arm_group_name', 'dexia_arm')
        self.declare_parameter('avoid_collisions', False)
        self.declare_parameter('use_current_ee_orientation', True)
        self.declare_parameter('joint_states_best_effort_qos', True)
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('arm_joint_names', [f'joint_{i + 1}' for i in range(6)])
        self.declare_parameter('joint_command_topic', '/dexia/command/joints')
        self.declare_parameter('gripper_command_topic', '/dexia/command/gripper')
        self.declare_parameter('ik_service', '/compute_ik')
        self.declare_parameter('ik_timeout_sec', 0.15)
        self.declare_parameter('command_min_period_sec', 0.05)
        self.declare_parameter('max_step_m', 0.015)
        self.declare_parameter('min_goal_delta_m', 0.006)
        self.declare_parameter('depth_scale_m_per_mm', 0.0012)
        self.declare_parameter('pixel_scale_m_per_px', 0.0008)
        self.declare_parameter('axis_gain_depth_to_x', 1.0)
        self.declare_parameter('axis_gain_px_to_y', 1.0)
        self.declare_parameter('axis_gain_px_to_z', 1.0)
        self.declare_parameter('x_limits', [0.28, 0.42])
        self.declare_parameter('y_limits', [-0.13, 0.13])
        self.declare_parameter('z_limits', [0.055, 0.28])
        self.declare_parameter('initial_pose_xyz', [0.34, 0.0, 0.20])
        self.declare_parameter('joint_lpf_alpha', 0.35)
        self.declare_parameter('joint_56_lpf_alpha', 0.25)
        self.declare_parameter('joint_56_max_delta_rad', 0.08)
        self.declare_parameter('joint_1_y_coupling', 0.42)
        self.declare_parameter('gripper_debounce_sec', 0.3)
        self.declare_parameter('pre_track_enabled', True)
        self.declare_parameter('pre_track_joint_degrees', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('pre_track_timeout_sec', 4.0)
        self.declare_parameter('pre_track_tolerance_rad', 0.12)
        self.declare_parameter('pre_track_resend_sec', 0.12)
        self.declare_parameter('shutdown_home_publish_count', 5)
        self.declare_parameter('coupled_y_limit_enabled', True)
        self.declare_parameter('coupled_y_limit_start_z', 0.265)
        self.declare_parameter('coupled_y_limit_end_z', 0.28)
        self.declare_parameter('coupled_y_limit_at_end_z', 0.11)
        self.declare_parameter('coupled_x_max_enabled', True)
        self.declare_parameter('coupled_x_max_start_z', 0.265)
        self.declare_parameter('coupled_x_max_end_z', 0.28)
        self.declare_parameter('coupled_x_max_at_end_z', 0.36)
        self.declare_parameter('ik_retry_on_fail', True)
        self.declare_parameter('ik_max_retries', 2)
        self.declare_parameter('ik_retry_z_max', 0.26)
        self.declare_parameter('ik_retry_x_max', 0.38)
        self.declare_parameter('ik_retry_y_scale', 0.85)
        self.declare_parameter('moveit_startup_wait_sec', 0.0)
        self.declare_parameter('first_ik_service_timeout_sec', 30.0)

        self._state = TrackState.IDLE
        self._prev_gesture = 'None'
        self._auto_start = bool(self.get_parameter('auto_start_tracking').value)

        self._target_frame = str(self.get_parameter('target_frame_id').value)
        self._ik_link = str(self.get_parameter('ik_link_name').value)
        self._arm_group = str(self.get_parameter('arm_group_name').value)
        self._avoid_collisions = bool(self.get_parameter('avoid_collisions').value)
        self._use_tf_orientation = bool(self.get_parameter('use_current_ee_orientation').value)
        self._joint_states_topic = str(self.get_parameter('joint_states_topic').value)
        self._arm_joint_names = [str(v) for v in self.get_parameter('arm_joint_names').value]
        self._ik_service = str(self.get_parameter('ik_service').value)
        self._ik_timeout = max(0.02, float(self.get_parameter('ik_timeout_sec').value))
        self._cmd_period = max(0.02, float(self.get_parameter('command_min_period_sec').value))
        self._max_step = max(0.001, float(self.get_parameter('max_step_m').value))
        self._min_goal_delta = max(0.001, float(self.get_parameter('min_goal_delta_m').value))
        self._dscale = float(self.get_parameter('depth_scale_m_per_mm').value)
        self._pscale = float(self.get_parameter('pixel_scale_m_per_px').value)
        self._gx = float(self.get_parameter('axis_gain_depth_to_x').value)
        self._gy = float(self.get_parameter('axis_gain_px_to_y').value)
        self._gz = float(self.get_parameter('axis_gain_px_to_z').value)
        self._x_limits = self._read_pair('x_limits', [0.28, 0.42])
        self._y_limits = self._read_pair('y_limits', [-0.13, 0.13])
        self._z_limits = self._read_pair('z_limits', [0.055, 0.28])
        ip = list(self.get_parameter('initial_pose_xyz').value)
        self._initial_xyz = [float(ip[0]), float(ip[1]), float(ip[2])] if len(ip) >= 3 else [0.34, 0.0, 0.20]
        self._joint_lpf = max(0.05, min(1.0, float(self.get_parameter('joint_lpf_alpha').value)))
        self._j56_lpf = max(0.05, min(1.0, float(self.get_parameter('joint_56_lpf_alpha').value)))
        self._j56_max_d = max(0.01, float(self.get_parameter('joint_56_max_delta_rad').value))
        self._j1_y_coupling = float(self.get_parameter('joint_1_y_coupling').value)
        self._grip_db = max(0.05, float(self.get_parameter('gripper_debounce_sec').value))
        self._pre_track = bool(self.get_parameter('pre_track_enabled').value)
        self._pre_deg = self._read_degrees('pre_track_joint_degrees', [0.0] * 6)
        self._pre_timeout = max(0.5, float(self.get_parameter('pre_track_timeout_sec').value))
        self._pre_tol = max(0.02, float(self.get_parameter('pre_track_tolerance_rad').value))
        self._pre_resend = max(0.05, float(self.get_parameter('pre_track_resend_sec').value))
        self._shutdown_pub_n = max(1, int(self.get_parameter('shutdown_home_publish_count').value))

        self._c_y_en = bool(self.get_parameter('coupled_y_limit_enabled').value)
        self._c_y_z0 = float(self.get_parameter('coupled_y_limit_start_z').value)
        self._c_y_z1 = float(self.get_parameter('coupled_y_limit_end_z').value)
        self._c_y_at = abs(float(self.get_parameter('coupled_y_limit_at_end_z').value))
        self._c_x_en = bool(self.get_parameter('coupled_x_max_enabled').value)
        self._c_x_z0 = float(self.get_parameter('coupled_x_max_start_z').value)
        self._c_x_z1 = float(self.get_parameter('coupled_x_max_end_z').value)
        self._c_x_at = float(self.get_parameter('coupled_x_max_at_end_z').value)
        self._ik_retry = bool(self.get_parameter('ik_retry_on_fail').value)
        self._ik_max_r = max(0, int(self.get_parameter('ik_max_retries').value))
        self._ik_rz = float(self.get_parameter('ik_retry_z_max').value)
        self._ik_rx = float(self.get_parameter('ik_retry_x_max').value)
        self._ik_ry = max(0.1, min(1.0, float(self.get_parameter('ik_retry_y_scale').value)))
        self._moveit_startup_wait_sec = max(0.0, float(self.get_parameter('moveit_startup_wait_sec').value))
        self._first_ik_svc_timeout = max(1.0, float(self.get_parameter('first_ik_service_timeout_sec').value))

        js_be = bool(self.get_parameter('joint_states_best_effort_qos').value)
        self._js_qos = (
            qos_profile_sensor_data
            if js_be
            else QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=20,
            )
        )

        self._tf_buffer = tf2_ros.Buffer(cache_time=RclDuration(seconds=30.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._tf_warned = False

        self._latest_js: Optional[JointState] = None
        self._last_pose: Optional[PoseStamped] = None
        self._offset_px: float = 0.0
        self._offset_py: float = 0.0
        self._offset_pz: float = 0.0
        self._initial_base = [self._initial_xyz[0], self._initial_xyz[1], self._initial_xyz[2]]
        self._frozen_goal = Pose()
        self._last_cmd_pose: Optional[Pose] = None
        self._ik_inflight = False
        self._last_cmd_t = 0.0
        self._smoothed_joints: Optional[List[float]] = None
        self._prev_j5: Optional[float] = None
        self._prev_j6: Optional[float] = None

        self._pre_started = 0.0
        self._pre_last_send = 0.0
        self._pre_done = not self._pre_track

        self._last_grip_t = 0.0
        self._last_grip_cmd = ''

        self._shutdown_stage = 0
        self._shutdown_count = 0
        self._last_ik_warn = 0.0
        self._last_seed_warn = 0.0
        self._last_ik_fail_warn = 0.0
        self._started_at = self.get_clock().now()
        self._first_ik_service_probe = True
        self._logged_startup_wait = False
        self._logged_moveit_ready = False

        jc = str(self.get_parameter('joint_command_topic').value)
        gc = str(self.get_parameter('gripper_command_topic').value)
        self._pub_js = self.create_publisher(JointState, jc, 10)
        self._pub_grip = self.create_publisher(String, gc, 10)

        pt = str(self.get_parameter('pose_topic').value)
        gt = str(self.get_parameter('gesture_topic').value)
        self.create_subscription(PoseStamped, pt, self._on_pose, 10)
        self.create_subscription(String, gt, self._on_gesture, 10)
        self.create_subscription(JointState, self._joint_states_topic, self._on_js, self._js_qos)

        self._ik_client = self.create_client(GetPositionIK, self._ik_service)

        self._timer = self.create_timer(0.02, self._control_tick)
        self.get_logger().info(
            'hand_controller_node ready | '
            f'auto_start={self._auto_start}, thumb_up=pause, thumb_down=stop+home | '
            f'joint_states_qos={"BEST_EFFORT" if js_be else "RELIABLE"} | '
            f'moveit_startup_wait_sec={self._moveit_startup_wait_sec:.1f}'
        )

    def _read_pair(self, key: str, default: List[float]) -> List[float]:
        v = self.get_parameter(key).value
        if isinstance(v, (list, tuple)) and len(v) == 2:
            return [float(v[0]), float(v[1])]
        return default

    def _read_degrees(self, key: str, default: List[float]) -> List[float]:
        v = self.get_parameter(key).value
        if not isinstance(v, (list, tuple)) or len(v) != 6:
            return list(default)
        out: List[float] = []
        for x in v:
            try:
                out.append(float(x))
            except (TypeError, ValueError):
                out.append(0.0)
        return out

    def _on_js(self, msg: JointState) -> None:
        self._latest_js = msg

    def _on_pose(self, msg: PoseStamped) -> None:
        self._last_pose = msg

    def _on_gesture(self, msg: String) -> None:
        g = (msg.data or 'None').strip()
        edge_up = self._prev_gesture != 'Thumb_Up' and g == 'Thumb_Up'
        edge_down = self._prev_gesture != 'Thumb_Down' and g == 'Thumb_Down'
        edge_release_thumb = self._prev_gesture == 'Thumb_Up' and g != 'Thumb_Up'

        if edge_down:
            self._begin_shutdown()
            self._prev_gesture = g
            return

        if self._state == TrackState.SHUTDOWN:
            self._prev_gesture = g
            return

        if edge_up:
            if self._state in (TrackState.IDLE, TrackState.TRACKING):
                self._state = (
                    TrackState.CALIBRATING if self._state == TrackState.IDLE else TrackState.PAUSED
                )
                if self._state == TrackState.PAUSED and self._last_cmd_pose is not None:
                    self._frozen_goal = self._copy_pose(self._last_cmd_pose)
                self.get_logger().info(f'Gesture: hold Thumb_Up → {self._state.name}')

        if edge_release_thumb:
            if self._state == TrackState.CALIBRATING:
                self._capture_anchor()
                self._pre_done = not self._pre_track
                self._pre_started = 0.0
                self._state = TrackState.TRACKING
                self.get_logger().info('Release Thumb_Up → TRACKING (anchor set)')
            elif self._state == TrackState.PAUSED:
                self._capture_anchor()
                self._state = TrackState.TRACKING
                self.get_logger().info('Release Thumb_Up → TRACKING (re-anchor)')

        # Gripper (debounced), not during calibrating thumb hold? Allow in TRACKING and PAUSED and IDLE
        now = time.time()
        if g == 'Closed_Fist' and now - self._last_grip_t > self._grip_db:
            if self._last_grip_cmd != 'close':
                self._pub_grip.publish(String(data='close'))
                self._last_grip_cmd = 'close'
                self._last_grip_t = now
        elif g == 'Open_Palm' and now - self._last_grip_t > self._grip_db:
            if self._last_grip_cmd != 'open':
                self._pub_grip.publish(String(data='open'))
                self._last_grip_cmd = 'open'
                self._last_grip_t = now

        self._prev_gesture = g

    def _capture_anchor(self) -> None:
        if self._last_pose is None:
            return
        self._offset_px = float(self._last_pose.pose.position.x)
        self._offset_py = float(self._last_pose.pose.position.y)
        self._offset_pz = float(self._last_pose.pose.position.z)
        pos = self._lookup_ee_xyz()
        if pos is not None:
            self._initial_base = list(pos)
        else:
            self._initial_base = list(self._initial_xyz)
            self.get_logger().warn('TF grasp_frame unavailable — using initial_pose_xyz anchor')
        self._last_cmd_pose = None
        self._smoothed_joints = None
        self._prev_j5 = None
        self._prev_j6 = None

    def _lookup_ee_xyz(self) -> Optional[List[float]]:
        try:
            tr = self._tf_buffer.lookup_transform(
                self._target_frame,
                self._ik_link,
                rclpy.time.Time(),
                timeout=RclDuration(nanoseconds=int(0.2 * 1e9)),
            )
            return [
                float(tr.transform.translation.x),
                float(tr.transform.translation.y),
                float(tr.transform.translation.z),
            ]
        except tf2_ros.TransformException as ex:
            if not self._tf_warned:
                self.get_logger().warn(f'TF {self._target_frame}→{self._ik_link}: {ex}')
                self._tf_warned = True
            return None

    def _begin_shutdown(self) -> None:
        self.get_logger().warn('Thumb_Down → shutdown (home joints)')
        self._state = TrackState.SHUTDOWN
        self._shutdown_stage = 1
        self._shutdown_count = 0

    def _copy_pose(self, p: Pose) -> Pose:
        q = Pose()
        q.position.x = float(p.position.x)
        q.position.y = float(p.position.y)
        q.position.z = float(p.position.z)
        q.orientation.x = float(p.orientation.x)
        q.orientation.y = float(p.orientation.y)
        q.orientation.z = float(p.orientation.z)
        q.orientation.w = float(p.orientation.w)
        return q

    def _pose_for_ik(self, target: Pose) -> Pose:
        out = self._copy_pose(target)
        if not self._use_tf_orientation:
            return out
        try:
            tr = self._tf_buffer.lookup_transform(
                self._target_frame,
                self._ik_link,
                rclpy.time.Time(),
                timeout=RclDuration(nanoseconds=int(0.15 * 1e9)),
            )
            out.orientation.x = float(tr.transform.rotation.x)
            out.orientation.y = float(tr.transform.rotation.y)
            out.orientation.z = float(tr.transform.rotation.z)
            out.orientation.w = float(tr.transform.rotation.w)
        except tf2_ros.TransformException:
            pass
        return out

    def _clamp_pose(self, pose: Pose) -> Pose:
        c = self._copy_pose(pose)
        c.position.x = max(self._x_limits[0], min(self._x_limits[1], c.position.x))
        c.position.y = max(self._y_limits[0], min(self._y_limits[1], c.position.y))
        c.position.z = max(self._z_limits[0], min(self._z_limits[1], c.position.z))
        if self._c_y_en:
            z = c.position.z
            max_y = max(abs(self._y_limits[0]), abs(self._y_limits[1]))
            if self._c_y_z1 > self._c_y_z0 and z > self._c_y_z0:
                t = min(1.0, (z - self._c_y_z0) / (self._c_y_z1 - self._c_y_z0))
                max_y = (1.0 - t) * max_y + t * self._c_y_at
            c.position.y = max(-max_y, min(max_y, c.position.y))
        if self._c_x_en:
            z = c.position.z
            max_x = self._x_limits[1]
            if self._c_x_z1 > self._c_x_z0 and z > self._c_x_z0:
                t = min(1.0, (z - self._c_x_z0) / (self._c_x_z1 - self._c_x_z0))
                max_x = (1.0 - t) * self._x_limits[1] + t * self._c_x_at
            c.position.x = max(self._x_limits[0], min(max_x, c.position.x))
        return c

    def _step_towards(self, cur: Pose, goal: Pose) -> Pose:
        dx = goal.position.x - cur.position.x
        dy = goal.position.y - cur.position.y
        dz = goal.position.z - cur.position.z
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        if dist < 1e-9 or dist <= self._max_step:
            return self._copy_pose(goal)
        s = self._max_step / dist
        out = self._copy_pose(cur)
        out.position.x += dx * s
        out.position.y += dy * s
        out.position.z += dz * s
        out.orientation = self._copy_pose(goal).orientation
        return out

    def _dist(self, a: Pose, b: Pose) -> float:
        dx = a.position.x - b.position.x
        dy = a.position.y - b.position.y
        dz = a.position.z - b.position.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    def _make_seed(self) -> Optional[JointState]:
        src = self._latest_js
        if src is None or not src.name or len(src.name) != len(src.position):
            return None
        seed = JointState()
        seed.header.stamp = self.get_clock().now().to_msg()
        seed.name = [str(n) for n in src.name]
        seed.position = [float(p) for p in src.position]
        seed.velocity = []
        seed.effort = []
        return seed

    def _current_arm(self) -> Optional[List[float]]:
        js = self._latest_js
        if js is None or not js.name:
            return None
        m = {n: float(p) for n, p in zip(js.name, js.position)}
        try:
            return [m[n] for n in self._arm_joint_names]
        except KeyError:
            return None

    def _publish_home_rad(self) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self._arm_joint_names)
        cmd.position = [0.0] * len(self._arm_joint_names)
        self._pub_js.publish(cmd)

    def _pre_track_tick(self) -> bool:
        """Return True if caller should skip IK this cycle."""
        if self._pre_done:
            return False
        now = time.time()
        cur = self._current_arm()
        target = [math.radians(d) for d in self._pre_deg]
        if cur is None:
            if self._pre_started <= 0.0:
                self._pre_started = now
                self._pre_last_send = now
                self._publish_rad(target)
                self.get_logger().info(
                    f'Pre-track: attente / joint_states pour {self._arm_joint_names} — envoi cible {self._pre_deg}°'
                )
            elif now - self._pre_last_send >= self._pre_resend:
                self._publish_rad(target)
                self._pre_last_send = now
            return True
        if self._pre_started <= 0.0:
            self._pre_started = now
            self._pre_last_send = now
            self._publish_rad(target)
            self.get_logger().info(f'Pre-track: sending joints to {self._pre_deg} deg')
            return True
        ok = all(abs(c - t) <= self._pre_tol for c, t in zip(cur, target))
        if ok or now - self._pre_started > self._pre_timeout:
            self._pre_done = True
            if not ok:
                self.get_logger().warn('Pre-track timeout — continuing')
            return False
        if now - self._pre_last_send >= self._pre_resend:
            self._publish_rad(target)
            self._pre_last_send = now
        return True

    def _publish_rad(self, rads: List[float]) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self._arm_joint_names)
        cmd.position = [float(x) for x in rads]
        self._pub_js.publish(cmd)

    def _desired_pose_from_hand(self) -> Optional[Pose]:
        if self._last_pose is None:
            return None
        dx_px = float(self._last_pose.pose.position.x) - self._offset_px
        dy_px = float(self._last_pose.pose.position.y) - self._offset_py
        dz_mm = float(self._last_pose.pose.position.z) - self._offset_pz
        goal = Pose()
        goal.position.x = self._initial_base[0] + dz_mm * self._dscale * self._gx
        goal.position.y = self._initial_base[1] + dx_px * self._pscale * self._gy
        goal.position.z = self._initial_base[2] - dy_px * self._pscale * self._gz
        ref = self._pose_for_ik(goal)
        return self._clamp_pose(ref)

    def _control_tick(self) -> None:
        if self._state == TrackState.SHUTDOWN:
            self._shutdown_count += 1
            self._publish_home_rad()
            if self._shutdown_count >= self._shutdown_pub_n:
                self.get_logger().info('Shutdown complete.')
                try:
                    self.destroy_timer(self._timer)
                except Exception:
                    pass
                rclpy.shutdown()
            return

        if self._moveit_startup_wait_sec > 1e-6:
            elapsed = (self.get_clock().now() - self._started_at).nanoseconds * 1e-9
            if elapsed < self._moveit_startup_wait_sec:
                if not self._logged_startup_wait:
                    self._logged_startup_wait = True
                    self.get_logger().info(
                        f'Attente demarrage MoveIt / pont ({self._moveit_startup_wait_sec:.0f}s) — bras reel.'
                    )
                return
            if not self._logged_moveit_ready:
                self._logged_moveit_ready = True
                self.get_logger().info('Fin attente demarrage : controle actif.')

        if self._state in (TrackState.IDLE, TrackState.CALIBRATING):
            if self._auto_start and self._state == TrackState.IDLE and self._last_pose is not None:
                self._capture_anchor()
                self._state = TrackState.TRACKING
                self._pre_done = not self._pre_track
                self._pre_started = 0.0
            return

        if self._state == TrackState.PAUSED:
            if self._ik_inflight:
                return
            now = time.time()
            if now - self._last_cmd_t < self._cmd_period:
                return
            self._send_ik(self._frozen_goal, retry=0)
            return

        if self._state != TrackState.TRACKING:
            return

        if self._pre_track_tick():
            return

        goal_full = self._desired_pose_from_hand()
        if goal_full is None:
            return

        base = self._last_cmd_pose
        if base is None:
            base = self._copy_pose(goal_full)
        stepped = self._step_towards(base, goal_full)
        if self._last_cmd_pose is not None and self._dist(stepped, self._last_cmd_pose) < self._min_goal_delta:
            return

        now = time.time()
        if now - self._last_cmd_t < self._cmd_period:
            return

        self._send_ik(stepped, retry=0)

    def _fallback_pose(self, pose: Pose) -> Pose:
        fb = self._copy_pose(pose)
        fb.position.y *= self._ik_ry
        fb.position.z = min(fb.position.z, self._ik_rz)
        fb.position.x = min(fb.position.x, self._ik_rx)
        return self._clamp_pose(fb)

    def _send_ik(self, target_pose: Pose, retry: int) -> None:
        if self._ik_inflight:
            return
        if self._first_ik_service_probe:
            self.get_logger().info(
                f'Attente du service IK {self._ik_service} (max {self._first_ik_svc_timeout:.0f}s)...'
            )
            ok = self._ik_client.wait_for_service(timeout_sec=self._first_ik_svc_timeout)
            self._first_ik_service_probe = False
            if not ok:
                self.get_logger().warn(
                    f'Service IK indisponible apres {self._first_ik_svc_timeout:.0f}s: {self._ik_service}'
                )
                return
        elif not self._ik_client.wait_for_service(timeout_sec=0.25):
            now = time.time()
            if now - self._last_ik_warn > 5.0:
                self._last_ik_warn = now
                self.get_logger().warn(f'Service IK absent ou lent: {self._ik_service}')
            return

        seed = self._make_seed()
        if seed is None:
            now = time.time()
            if now - self._last_seed_warn > 3.0:
                self._last_seed_warn = now
                self.get_logger().warn(
                    f'Pas de graine IK: verifier {self._joint_states_topic} contient '
                    f'{self._arm_joint_names} (QoS joint_states_best_effort_qos sur bras reel: true)'
                )
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = self._arm_group
        req.ik_request.ik_link_name = self._ik_link
        req.ik_request.pose_stamped.header.frame_id = self._target_frame
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose = self._pose_for_ik(target_pose)
        req.ik_request.avoid_collisions = self._avoid_collisions
        sec = int(self._ik_timeout)
        ns = int(round((self._ik_timeout - sec) * 1e9))
        req.ik_request.timeout = BuiltinDuration(sec=sec, nanosec=ns)
        req.ik_request.robot_state.joint_state = seed

        self._ik_inflight = True
        self._last_cmd_t = time.time()
        fut = self._ik_client.call_async(req)
        fut.add_done_callback(lambda f, tp=self._copy_pose(target_pose), r=retry: self._ik_cb(f, tp, r))

    def _ik_cb(self, fut, target_pose: Pose, retry: int) -> None:
        self._ik_inflight = False
        if fut.exception():
            self.get_logger().error(str(fut.exception()))
            return
        res: GetPositionIK.Response = fut.result()
        if res.error_code.val != 1:
            now = time.time()
            if now - self._last_ik_fail_warn > 2.0:
                self._last_ik_fail_warn = now
                self.get_logger().warn(
                    f'IK echec code={res.error_code.val} pos='
                    f'({target_pose.position.x:.3f},{target_pose.position.y:.3f},{target_pose.position.z:.3f})'
                )
            if self._ik_retry and retry < self._ik_max_r:
                fb = self._fallback_pose(target_pose)
                if self._dist(fb, target_pose) > 1e-4:
                    self._send_ik(fb, retry + 1)
            return

        sol = res.solution.joint_state
        m = {n: float(p) for n, p in zip(sol.name, sol.position)}
        try:
            cmd_pos = [m[n] for n in self._arm_joint_names]
        except KeyError:
            return

        q_lim = math.pi / 2.0 * 0.99
        y_tool = float(target_pose.position.y)
        if abs(self._j1_y_coupling) > 1e-6 and len(cmd_pos) >= 1:
            cmd_pos[0] = max(-q_lim, min(q_lim, cmd_pos[0] + self._j1_y_coupling * y_tool))

        if 'joint_5' in self._arm_joint_names:
            i5 = self._arm_joint_names.index('joint_5')
            tgt = cmd_pos[i5]
            prev = self._prev_j5 if self._prev_j5 is not None else tgt
            sm = self._j56_lpf * tgt + (1.0 - self._j56_lpf) * prev
            d = max(-self._j56_max_d, min(self._j56_max_d, sm - prev))
            sm = prev + d
            self._prev_j5 = sm
            cmd_pos[i5] = max(-q_lim, min(q_lim, sm))

        if 'joint_6' in self._arm_joint_names:
            i6 = self._arm_joint_names.index('joint_6')
            tgt = cmd_pos[i6]
            prev = self._prev_j6 if self._prev_j6 is not None else tgt
            sm = self._j56_lpf * tgt + (1.0 - self._j56_lpf) * prev
            d = max(-self._j56_max_d, min(self._j56_max_d, sm - prev))
            sm = prev + d
            self._prev_j6 = sm
            cmd_pos[i6] = max(-q_lim, min(q_lim, sm))

        if self._smoothed_joints is None:
            self._smoothed_joints = list(cmd_pos)
        else:
            self._smoothed_joints = [
                self._joint_lpf * c + (1.0 - self._joint_lpf) * p
                for c, p in zip(cmd_pos, self._smoothed_joints)
            ]

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(self._arm_joint_names)
        out.position = [float(x) for x in self._smoothed_joints]
        self._pub_js.publish(out)

        self._last_cmd_pose = self._copy_pose(target_pose)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = HandControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
