#!/usr/bin/env python3
"""Follow hand targets with streaming IK and drive arm joints in near real time."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

try:
    from franka_msgs.action import Grasp

    HAS_FRANKA_MSGS = True
except ImportError:
    HAS_FRANKA_MSGS = False

try:
    from control_msgs.action import GripperCommand as ControlGripperCommand

    HAS_CONTROL_GRIPPER = True
except ImportError:
    HAS_CONTROL_GRIPPER = False


class HandFollower(Node):
    def __init__(self) -> None:
        super().__init__('hand_follower')

        self.declare_parameter('return_home_on_open', False)
        self.declare_parameter('goal_throttle_sec', 0.10)
        self.declare_parameter('min_goal_delta_m', 0.010)
        self.declare_parameter('failure_cooldown_sec', 0.8)
        self.declare_parameter('failure_recovery_delta_m', 0.03)
        self.declare_parameter('ik_timeout_sec', 0.08)
        self.declare_parameter('avoid_collisions', False)
        self.declare_parameter('arm_group_name', 'arm')
        self.declare_parameter('ik_link_name', 'grasp_frame')
        self.declare_parameter('target_frame_id', 'world')
        self.declare_parameter('x_limits', [0.30, 0.41])
        self.declare_parameter('y_limits', [-0.12, 0.12])
        self.declare_parameter('z_limits', [0.20, 0.32])
        self.declare_parameter('arm_joint_names', [f'joint_{i + 1}' for i in range(6)])
        self.declare_parameter('joint_command_topic', '/dexia/command/joints')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('ik_service', '/compute_ik')
        self.declare_parameter('gripper_action_name', '/gripper_controller/gripper_cmd')
        self.declare_parameter('coupled_y_limit_enabled', True)
        self.declare_parameter('coupled_y_limit_start_z', 0.28)
        self.declare_parameter('coupled_y_limit_end_z', 0.30)
        self.declare_parameter('coupled_y_limit_at_end_z', 0.08)
        self.declare_parameter('coupled_x_max_enabled', True)
        self.declare_parameter('coupled_x_max_start_z', 0.28)
        self.declare_parameter('coupled_x_max_end_z', 0.30)
        self.declare_parameter('coupled_x_max_at_end_z', 0.36)
        self.declare_parameter('ik_retry_on_fail', True)
        self.declare_parameter('ik_max_retries', 1)
        self.declare_parameter('ik_retry_z_max', 0.29)
        self.declare_parameter('ik_retry_x_max', 0.36)
        self.declare_parameter('ik_retry_y_scale', 0.85)

        self.return_home_on_open = bool(self.get_parameter('return_home_on_open').value)
        self.goal_throttle_sec = max(0.02, float(self.get_parameter('goal_throttle_sec').value))
        self.min_goal_delta_m = max(0.001, float(self.get_parameter('min_goal_delta_m').value))
        self.failure_cooldown_sec = max(
            0.1, float(self.get_parameter('failure_cooldown_sec').value)
        )
        self.failure_recovery_delta_m = max(
            0.003, float(self.get_parameter('failure_recovery_delta_m').value)
        )
        self.ik_timeout_sec = max(0.02, float(self.get_parameter('ik_timeout_sec').value))
        self.avoid_collisions = bool(self.get_parameter('avoid_collisions').value)
        self.arm_group_name = str(self.get_parameter('arm_group_name').value)
        self.ik_link_name = str(self.get_parameter('ik_link_name').value)
        self.target_frame_id = str(self.get_parameter('target_frame_id').value)
        self.x_limits = self._read_limits('x_limits', [0.30, 0.41])
        self.y_limits = self._read_limits('y_limits', [-0.12, 0.12])
        self.z_limits = self._read_limits('z_limits', [0.20, 0.30])
        self.arm_joint_names = [str(v) for v in self.get_parameter('arm_joint_names').value]
        self.joint_command_topic = str(self.get_parameter('joint_command_topic').value)
        self.joint_states_topic = str(self.get_parameter('joint_states_topic').value)
        self.ik_service = str(self.get_parameter('ik_service').value)
        self.gripper_action_name = str(self.get_parameter('gripper_action_name').value)
        self.coupled_y_limit_enabled = bool(self.get_parameter('coupled_y_limit_enabled').value)
        self.coupled_y_limit_start_z = float(self.get_parameter('coupled_y_limit_start_z').value)
        self.coupled_y_limit_end_z = float(self.get_parameter('coupled_y_limit_end_z').value)
        self.coupled_y_limit_at_end_z = abs(
            float(self.get_parameter('coupled_y_limit_at_end_z').value)
        )
        self.coupled_x_max_enabled = bool(self.get_parameter('coupled_x_max_enabled').value)
        self.coupled_x_max_start_z = float(self.get_parameter('coupled_x_max_start_z').value)
        self.coupled_x_max_end_z = float(self.get_parameter('coupled_x_max_end_z').value)
        self.coupled_x_max_at_end_z = float(self.get_parameter('coupled_x_max_at_end_z').value)
        self.ik_retry_on_fail = bool(self.get_parameter('ik_retry_on_fail').value)
        self.ik_max_retries = max(0, int(self.get_parameter('ik_max_retries').value))
        self.ik_retry_z_max = float(self.get_parameter('ik_retry_z_max').value)
        self.ik_retry_x_max = float(self.get_parameter('ik_retry_x_max').value)
        self.ik_retry_y_scale = max(0.1, min(1.0, float(self.get_parameter('ik_retry_y_scale').value)))

        self.ik_client = self.create_client(GetPositionIK, self.ik_service)
        self.joint_command_pub = self.create_publisher(JointState, self.joint_command_topic, 10)

        self.subscription_pose = self.create_subscription(
            PoseStamped, 'target_hand_pose', self.pose_callback, 10
        )
        self.subscription_gripper = self.create_subscription(
            String, 'gripper_command', self.gripper_callback, 10
        )
        self.subscription_joint_states = self.create_subscription(
            JointState, self.joint_states_topic, self.joint_states_callback, 20
        )

        if HAS_FRANKA_MSGS:
            self.gripper_client = ActionClient(self, Grasp, 'panda_gripper/grasp')
            self.get_logger().info('Action Client Gripper (Grasp) initialisé.')
        else:
            self.gripper_client = None
            self.get_logger().warn('Franka Msgs non trouvés.')

        if HAS_CONTROL_GRIPPER:
            self.gripper_control_client = ActionClient(
                self,
                ControlGripperCommand,
                self.gripper_action_name,
            )
            self.get_logger().info(
                f'Action Client Gripper ros2_control initialisé ({self.gripper_action_name}).'
            )
        else:
            self.gripper_control_client = None
            self.get_logger().warn('control_msgs non trouvés. Fallback gripper indisponible.')

        self.home_pose = Pose()
        self.home_pose.position.x = 0.35
        self.home_pose.position.y = 0.0
        self.home_pose.position.z = 0.25
        self.home_pose.orientation.x = 1.0
        self.home_pose.orientation.y = 0.0
        self.home_pose.orientation.z = 0.0
        self.home_pose.orientation.w = 0.0

        self.last_gripper_state = 'open'
        self.is_returning_home = False
        self.ik_request_in_flight = False
        self.latest_joint_state: Optional[JointState] = None

        self.last_goal_send_time = 0.0
        self.last_feedback_log_time = 0.0
        self.last_ik_success_log_time = 0.0
        self.last_commanded_pose: Optional[Pose] = None
        self.last_failed_pose: Optional[Pose] = None
        self.last_failure_time = 0.0

        self.timer_init = self.create_timer(2.0, self.open_gripper_init)

        self.get_logger().info(
            'Suiveur de main prêt '
            f'(mode=IK_stream, throttle={self.goal_throttle_sec:.2f}s, '
            f'min_delta={self.min_goal_delta_m:.3f}m, '
            f'x={self.x_limits}, y={self.y_limits}, z={self.z_limits})'
        )

    def _read_limits(self, key: str, fallback):
        values = self.get_parameter(key).value
        if not isinstance(values, (list, tuple)) or len(values) != 2:
            return [float(fallback[0]), float(fallback[1])]
        return [float(values[0]), float(values[1])]

    def _copy_pose(self, pose: Pose) -> Pose:
        out = Pose()
        out.position.x = float(pose.position.x)
        out.position.y = float(pose.position.y)
        out.position.z = float(pose.position.z)
        out.orientation.x = float(pose.orientation.x)
        out.orientation.y = float(pose.orientation.y)
        out.orientation.z = float(pose.orientation.z)
        out.orientation.w = float(pose.orientation.w)
        return out

    def _pose_distance(self, a: Pose, b: Pose) -> float:
        dx = float(a.position.x) - float(b.position.x)
        dy = float(a.position.y) - float(b.position.y)
        dz = float(a.position.z) - float(b.position.z)
        return (dx * dx + dy * dy + dz * dz) ** 0.5

    def _clamp_pose(self, pose: Pose) -> Pose:
        clamped = self._copy_pose(pose)
        clamped.position.x = max(self.x_limits[0], min(self.x_limits[1], clamped.position.x))
        clamped.position.y = max(self.y_limits[0], min(self.y_limits[1], clamped.position.y))
        clamped.position.z = max(self.z_limits[0], min(self.z_limits[1], clamped.position.z))

        if self.coupled_y_limit_enabled:
            z = clamped.position.z
            z0 = self.coupled_y_limit_start_z
            z1 = self.coupled_y_limit_end_z
            max_y = max(abs(self.y_limits[0]), abs(self.y_limits[1]))
            if z1 > z0 and z > z0:
                t = min(1.0, (z - z0) / (z1 - z0))
                max_y = (1.0 - t) * max_y + t * self.coupled_y_limit_at_end_z
            clamped.position.y = max(-max_y, min(max_y, clamped.position.y))

        if self.coupled_x_max_enabled:
            z = clamped.position.z
            z0 = self.coupled_x_max_start_z
            z1 = self.coupled_x_max_end_z
            max_x = self.x_limits[1]
            if z1 > z0 and z > z0:
                t = min(1.0, (z - z0) / (z1 - z0))
                max_x = (1.0 - t) * self.x_limits[1] + t * self.coupled_x_max_at_end_z
            clamped.position.x = max(self.x_limits[0], min(max_x, clamped.position.x))

        return clamped

    def _fallback_pose_from_failed(self, pose: Pose) -> Pose:
        fallback = self._copy_pose(pose)
        fallback.position.y = fallback.position.y * self.ik_retry_y_scale
        fallback.position.z = min(fallback.position.z, self.ik_retry_z_max)
        fallback.position.x = min(fallback.position.x, self.ik_retry_x_max)
        return self._clamp_pose(fallback)

    def joint_states_callback(self, msg: JointState) -> None:
        if self.latest_joint_state is None and len(msg.name) > 0:
            self.get_logger().info(f'Premiers états de joints reçus: {msg.name}')
        self.latest_joint_state = msg
       

    def open_gripper_init(self) -> None:
        if self.last_gripper_state == 'open':
            self.get_logger().info('État initial : Ouverture du gripper et pose verticale...')
            self.gripper_callback(String(data='open'))
            self.go_to_vertical_pose()
        else:
            self.get_logger().info('Init gripper ignorée (commande utilisateur déjà reçue).')
        if hasattr(self, 'timer_init'):
            self.destroy_timer(self.timer_init)

    def go_to_vertical_pose(self) -> None:
        """Command all arm joints to 0.0 (vertical pose)."""
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self.arm_joint_names)
        # 0.0 radians is typically '90 degrees' in servo center-aligned systems.
        cmd.position = [0.0] * len(self.arm_joint_names)
        self.joint_command_pub.publish(cmd)
        self.get_logger().info(f'Pose verticale envoyée à {self.arm_joint_names}')

    def pose_callback(self, msg: PoseStamped) -> None:
        if self.is_returning_home or self.ik_request_in_flight:
            return

        now = time.time()
        if now - self.last_feedback_log_time > 2.0:
            self.get_logger().info(
                f'Pose reçue x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}, '
                f'z={msg.pose.position.z:.2f}, follows={not self.ik_request_in_flight}'
            )
            self.last_feedback_log_time = now

        if now - self.last_goal_send_time < self.goal_throttle_sec:
            return

        clamped_pose = self._clamp_pose(msg.pose)

        if self.last_commanded_pose is not None:
            if self._pose_distance(clamped_pose, self.last_commanded_pose) < self.min_goal_delta_m:
                return

        if (
            self.last_failed_pose is not None
            and now - self.last_failure_time < self.failure_cooldown_sec
            and self._pose_distance(clamped_pose, self.last_failed_pose) < self.failure_recovery_delta_m
        ):
            return

        self._send_ik_request(clamped_pose, source='track')

    def _send_ik_request(self, target_pose: Pose, source: str, retry_count: int = 0) -> None:
        if self.ik_request_in_flight:
            return

        if not self.ik_client.wait_for_service(timeout_sec=0.2):
            self.get_logger().warn(f'Service IK indisponible: {self.ik_service}')
            if source == 'home':
                self.is_returning_home = False
            return

        req = GetPositionIK.Request()
        req.ik_request.group_name = self.arm_group_name
        req.ik_request.ik_link_name = self.ik_link_name
        req.ik_request.pose_stamped.header.frame_id = self.target_frame_id
        req.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
        req.ik_request.pose_stamped.pose = target_pose
        req.ik_request.avoid_collisions = self.avoid_collisions

        timeout_sec = int(self.ik_timeout_sec)
        timeout_ns = int(round((self.ik_timeout_sec - timeout_sec) * 1e9))
        req.ik_request.timeout = Duration(sec=timeout_sec, nanosec=timeout_ns)

        if self.latest_joint_state is not None and len(self.latest_joint_state.name) > 0:
            req.ik_request.robot_state.joint_state = self.latest_joint_state
        else:
            # Avoid sending empty JointState which causes MoveIt errors.
            # If we don't have a seed, MoveIt will use the current group state if available.
            # But better to just skip one frame until we have joint states.
            self.get_logger().debug('Waiting for valid joint states before IK...')
            return

        self.ik_request_in_flight = True
        self.last_goal_send_time = time.time()

        target_copy = self._copy_pose(target_pose)
        future = self.ik_client.call_async(req)
        future.add_done_callback(
            lambda f, pose=target_copy, src=source, retries=retry_count: self._ik_response_callback(
                f, pose, src, retries
            )
        )

    def _ik_response_callback(
        self, future, target_pose: Pose, source: str, retry_count: int
    ) -> None:
        self.ik_request_in_flight = False

        if future.exception() is not None:
            self.get_logger().error(f'Erreur service IK: {future.exception()}')
            self.last_failed_pose = target_pose
            self.last_failure_time = time.time()
            if source == 'home':
                self.is_returning_home = False
            return

        response: GetPositionIK.Response = future.result()
        if response.error_code.val != 1:
            if (
                source == 'track'
                and self.ik_retry_on_fail
                and retry_count < self.ik_max_retries
            ):
                retry_pose = self._fallback_pose_from_failed(target_pose)
                if self._pose_distance(retry_pose, target_pose) > 1e-4:
                    self._send_ik_request(retry_pose, source='track', retry_count=retry_count + 1)
                    return
            self.get_logger().warn(
                f'IK impossible (code={response.error_code.val}) '
                f'pour x={target_pose.position.x:.2f}, y={target_pose.position.y:.2f}, '
                f'z={target_pose.position.z:.2f}'
            )
            self.last_failed_pose = target_pose
            self.last_failure_time = time.time()
            if source == 'home':
                self.is_returning_home = False
            return

        solution = response.solution.joint_state
        name_to_pos = {name: float(pos) for name, pos in zip(solution.name, solution.position)}
        missing = [name for name in self.arm_joint_names if name not in name_to_pos]
        if missing:
            self.get_logger().warn(f'IK OK mais joints manquants: {missing}')
            self.last_failed_pose = target_pose
            self.last_failure_time = time.time()
            if source == 'home':
                self.is_returning_home = False
            return

        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(self.arm_joint_names)
        cmd.position = [name_to_pos[name] for name in self.arm_joint_names]
        self.joint_command_pub.publish(cmd)

        self.last_commanded_pose = target_pose
        self.last_failed_pose = None
        self.last_failure_time = 0.0

        now = time.time()
        if now - self.last_ik_success_log_time > 2.0:
            self.get_logger().info(
                f'Commande joints envoyée (IK) -> x={target_pose.position.x:.2f}, '
                f'y={target_pose.position.y:.2f}, z={target_pose.position.z:.2f}'
            )
            self.last_ik_success_log_time = now

        if source == 'home':
            self.is_returning_home = False
            self.get_logger().info('Retour Home terminé.')

    def gripper_callback(self, msg: String) -> None:
        command = msg.data.strip().lower()
        if command == self.last_gripper_state:
            return

        if self.return_home_on_open and command == 'open' and self.last_gripper_state == 'close':
            self.get_logger().info('Relâchement -> Home.')
            self.is_returning_home = True
            self._send_ik_request(self.home_pose, source='home')

        self.last_gripper_state = command
        self.get_logger().info(f'Gripper : {command}')

        if HAS_FRANKA_MSGS and self.gripper_client and self.gripper_client.wait_for_server(timeout_sec=0.1):
            goal_msg = Grasp.Goal()
            goal_msg.width = 0.01 if command == 'close' else 0.08
            goal_msg.speed = 0.1
            goal_msg.force = 20.0
            self.gripper_client.send_goal_async(goal_msg)
            self.get_logger().info('Commande gripper envoyée via franka_msgs.')
            return

        if (
            self.gripper_control_client
            and self.gripper_control_client.wait_for_server(timeout_sec=0.2)
        ):
            goal_msg = ControlGripperCommand.Goal()
            goal_msg.command.position = 0.0 if command == 'close' else 0.02
            goal_msg.command.max_effort = 10.0
            self.gripper_control_client.send_goal_async(goal_msg)
            self.get_logger().info(
                f'Commande gripper envoyée via {self.gripper_action_name}.'
            )
            return

        self.get_logger().warn(
            'Aucun serveur de gripper dispo (ni franka_msgs ni action ros2_control).'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HandFollower()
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
