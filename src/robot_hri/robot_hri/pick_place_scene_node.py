#!/usr/bin/env python3
"""Pick-and-place scene manager for direct joint teleop.

Adds a graspable cube to the MoveIt planning scene and handles
attach/detach logic so the cube moves with the gripper.

When the gripper closes (Closed_Fist) and the grasp_frame is near
the cube → the cube is attached to the end-effector.
When the gripper opens (Open_Palm) while the cube is attached →
the cube is detached and placed at the current grasp_frame position.

Subscribes:
  /joint_states (JointState)          — for TF / proximity check
  /dexia/command/gripper (String)     — open / close notifications

Publishes:
  /planning_scene (PlanningScene)     — scene diff (add / attach / detach)
"""

from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Pose, TransformStamped
from moveit_msgs.msg import (
    AllowedCollisionEntry,
    AttachedCollisionObject,
    CollisionObject,
    ObjectColor,
    PlanningScene,
)
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, String
from sensor_msgs.msg import JointState

try:
    import tf2_ros
    HAS_TF2 = True
except ImportError:
    HAS_TF2 = False


class PickPlaceSceneNode(Node):
    """Manage a single graspable cube for hand-teleop pick & place."""

    def __init__(self) -> None:
        super().__init__('pick_place_scene_node')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('frame_id', 'base_link')

        # Cube properties
        self.declare_parameter('cube_id', 'pick_cube')
        self.declare_parameter('cube_size', 0.035)            # metres
        self.declare_parameter('cube_start_xyz', [0.25, 0.10, 0.06])
        self.declare_parameter('cube_rgba', [0.2, 0.6, 1.0, 0.95])  # blue

        # Place target (fixed)
        self.declare_parameter('place_target_xyz', [0.25, -0.10, 0.06])
        self.declare_parameter('place_target_rgba', [0.1, 0.9, 0.3, 0.4])  # green ghost

        # Attach parameters
        self.declare_parameter('attach_link', 'grasp_frame')
        self.declare_parameter('touch_links', [
            'gripper_left', 'gripper_right', 'grasp_frame',
        ])
        self.declare_parameter('attach_distance_m', 0.08)     # max distance to attach

        # Timing
        self.declare_parameter('scene_publish_period_sec', 1.0)
        self.declare_parameter('initial_publish_count', 5)

        # ── Read parameters ─────────────────────────────────────────
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.cube_id = str(self.get_parameter('cube_id').value)
        self.cube_size = float(self.get_parameter('cube_size').value)
        self.cube_start_xyz = [
            float(v) for v in self.get_parameter('cube_start_xyz').value
        ]
        self.cube_rgba = [
            float(v) for v in self.get_parameter('cube_rgba').value
        ]
        self.place_target_xyz = [
            float(v) for v in self.get_parameter('place_target_xyz').value
        ]
        self.place_target_rgba = [
            float(v) for v in self.get_parameter('place_target_rgba').value
        ]
        self.attach_link = str(self.get_parameter('attach_link').value)
        self.touch_links = [
            str(v) for v in self.get_parameter('touch_links').value
        ]
        self.attach_distance = float(self.get_parameter('attach_distance_m').value)
        self.scene_publish_period = float(
            self.get_parameter('scene_publish_period_sec').value
        )
        self.initial_publish_count = int(
            self.get_parameter('initial_publish_count').value
        )

        # ── State ───────────────────────────────────────────────────
        self.cube_attached = False
        self.cube_current_xyz = list(self.cube_start_xyz)
        self.gripper_state = 'open'
        self.prev_gripper_state = 'open'
        self.place_count = 0         # how many times we've placed
        self.init_publish_done = 0

        # TF buffer for querying grasp_frame position
        self.tf_buffer: Optional[tf2_ros.Buffer] = None
        self.tf_listener: Optional[tf2_ros.TransformListener] = None
        if HAS_TF2:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ── Publishers ──────────────────────────────────────────────
        self.scene_pub = self.create_publisher(PlanningScene, 'planning_scene', 10)

        # ── Subscribers ─────────────────────────────────────────────
        self.create_subscription(
            String, '/dexia/command/gripper', self._gripper_cb, 10
        )

        # ── Timers ──────────────────────────────────────────────────
        # Re-publish scene periodically to ensure MoveIt picks it up
        self.create_timer(self.scene_publish_period, self._scene_timer_cb)

        # Faster check for attach/detach logic
        self.create_timer(0.1, self._attach_logic_cb)

        self.get_logger().info(
            f'Pick&Place scene node ready | '
            f'cube={self.cube_id} at {self.cube_start_xyz}, '
            f'place_target={self.place_target_xyz}, '
            f'attach_dist={self.attach_distance:.3f}m'
        )

    # ── Helpers ─────────────────────────────────────────────────────

    def _make_collision_object(
        self, obj_id: str, xyz: list, size: float, operation: int
    ) -> CollisionObject:
        obj = CollisionObject()
        obj.id = obj_id
        obj.header.frame_id = self.frame_id
        obj.header.stamp = self.get_clock().now().to_msg()
        obj.operation = operation

        if operation in (CollisionObject.ADD, CollisionObject.MOVE):
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [size, size, size]
            obj.primitives.append(prim)

            pose = Pose()
            pose.position.x = xyz[0]
            pose.position.y = xyz[1]
            pose.position.z = xyz[2]
            pose.orientation.w = 1.0
            obj.primitive_poses.append(pose)

        return obj

    def _get_grasp_frame_xyz(self) -> Optional[list]:
        """Get the current position of grasp_frame in base_link frame via TF."""
        if self.tf_buffer is None:
            return None
        try:
            t: TransformStamped = self.tf_buffer.lookup_transform(
                self.frame_id, self.attach_link, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.1)
            )
            return [
                t.transform.translation.x,
                t.transform.translation.y,
                t.transform.translation.z,
            ]
        except Exception:
            return None

    def _distance(self, a: list, b: list) -> float:
        return math.sqrt(sum((ai - bi) ** 2 for ai, bi in zip(a, b)))

    def _publish_full_scene(self) -> None:
        """Publish the cube (and place target ghost) into the planning scene."""
        scene = PlanningScene()
        scene.is_diff = True
        # Minimal joint state to avoid MoveIt warnings
        scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        scene.robot_state.joint_state.name = ['joint_1']
        scene.robot_state.joint_state.position = [0.0]

        if not self.cube_attached:
            # Add the graspable cube
            cube = self._make_collision_object(
                self.cube_id, self.cube_current_xyz, self.cube_size, CollisionObject.ADD
            )
            scene.world.collision_objects.append(cube)

            # Color
            color = ObjectColor()
            color.id = self.cube_id
            color.color = ColorRGBA(
                r=self.cube_rgba[0], g=self.cube_rgba[1],
                b=self.cube_rgba[2], a=self.cube_rgba[3],
            )
            scene.object_colors.append(color)

        # Place target ghost (always visible)
        place_ghost_id = 'place_target_ghost'
        place_ghost = self._make_collision_object(
            place_ghost_id, self.place_target_xyz, self.cube_size, CollisionObject.ADD
        )
        scene.world.collision_objects.append(place_ghost)
        ghost_color = ObjectColor()
        ghost_color.id = place_ghost_id
        ghost_color.color = ColorRGBA(
            r=self.place_target_rgba[0], g=self.place_target_rgba[1],
            b=self.place_target_rgba[2], a=self.place_target_rgba[3],
        )
        scene.object_colors.append(ghost_color)

        # ACM: allow gripper links to touch the cube
        for link_name in self.touch_links + [self.attach_link]:
            for obj_id in [self.cube_id, place_ghost_id]:
                self._add_acm_pair(scene, link_name, obj_id)

        self.scene_pub.publish(scene)

    def _add_acm_pair(self, scene: PlanningScene, name_a: str, name_b: str) -> None:
        """Allow collision between two entities in the ACM."""
        names = scene.allowed_collision_matrix.entry_names
        entries = scene.allowed_collision_matrix.entry_values

        for name in (name_a, name_b):
            if name in names:
                continue
            names.append(name)
            for row in entries:
                row.enabled.append(False)
            new_row = AllowedCollisionEntry()
            new_row.enabled = [False] * len(names)
            entries.append(new_row)

        idx_a = names.index(name_a)
        idx_b = names.index(name_b)
        entries[idx_a].enabled[idx_b] = True
        entries[idx_b].enabled[idx_a] = True

    def _attach_cube(self) -> None:
        """Attach the cube to the grasp_frame link."""
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        scene.robot_state.joint_state.name = ['joint_1']
        scene.robot_state.joint_state.position = [0.0]

        # First remove from world
        remove_obj = CollisionObject()
        remove_obj.id = self.cube_id
        remove_obj.header.frame_id = self.frame_id
        remove_obj.operation = CollisionObject.REMOVE
        scene.world.collision_objects.append(remove_obj)

        # Then attach to end-effector
        attached = AttachedCollisionObject()
        attached.link_name = self.attach_link
        attached.object = self._make_collision_object(
            self.cube_id, [0.0, 0.0, 0.0], self.cube_size, CollisionObject.ADD
        )
        attached.object.header.frame_id = self.attach_link
        attached.touch_links = list(self.touch_links)
        scene.robot_state.attached_collision_objects.append(attached)

        self.scene_pub.publish(scene)
        self.cube_attached = True
        self.get_logger().info(
            f'🟢 PICK: Cube attached to {self.attach_link}!'
        )

    def _detach_cube(self, place_xyz: list) -> None:
        """Detach the cube and place it at the given position."""
        scene = PlanningScene()
        scene.is_diff = True
        scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        scene.robot_state.joint_state.name = ['joint_1']
        scene.robot_state.joint_state.position = [0.0]

        # Remove attached object
        detach = AttachedCollisionObject()
        detach.link_name = self.attach_link
        detach.object.id = self.cube_id
        detach.object.operation = CollisionObject.REMOVE
        scene.robot_state.attached_collision_objects.append(detach)

        # Re-add to world at current position
        placed_cube = self._make_collision_object(
            self.cube_id, place_xyz, self.cube_size, CollisionObject.ADD
        )
        scene.world.collision_objects.append(placed_cube)

        color = ObjectColor()
        color.id = self.cube_id
        color.color = ColorRGBA(
            r=self.cube_rgba[0], g=self.cube_rgba[1],
            b=self.cube_rgba[2], a=self.cube_rgba[3],
        )
        scene.object_colors.append(color)

        # ACM
        for link_name in self.touch_links + [self.attach_link]:
            self._add_acm_pair(scene, link_name, self.cube_id)

        self.scene_pub.publish(scene)
        self.cube_attached = False
        self.cube_current_xyz = list(place_xyz)
        self.place_count += 1
        self.get_logger().info(
            f'🔴 PLACE: Cube placed at [{place_xyz[0]:.3f}, {place_xyz[1]:.3f}, {place_xyz[2]:.3f}] '
            f'(place #{self.place_count})'
        )

    # ── Callbacks ───────────────────────────────────────────────────

    def _gripper_cb(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd in ('close', 'closed', 'fermer'):
            self.gripper_state = 'close'
        elif cmd in ('open', 'ouvrir'):
            self.gripper_state = 'open'

    def _scene_timer_cb(self) -> None:
        """Periodically re-publish the scene to keep MoveIt in sync."""
        if self.init_publish_done < self.initial_publish_count:
            self._publish_full_scene()
            self.init_publish_done += 1
            self.get_logger().info(
                f'Scene published ({self.init_publish_done}/{self.initial_publish_count})'
            )
        elif not self.cube_attached:
            # Occasional refresh
            self._publish_full_scene()

    def _attach_logic_cb(self) -> None:
        """Check if we should attach or detach the cube."""
        # Detect gripper state transition
        gripper_just_closed = (
            self.gripper_state == 'close' and self.prev_gripper_state != 'close'
        )
        gripper_just_opened = (
            self.gripper_state == 'open' and self.prev_gripper_state != 'open'
        )
        self.prev_gripper_state = self.gripper_state

        if gripper_just_closed and not self.cube_attached:
            # Try to attach
            grasp_xyz = self._get_grasp_frame_xyz()
            if grasp_xyz is None:
                self.get_logger().warn('Cannot read grasp_frame TF — attach skipped.')
                return

            dist = self._distance(grasp_xyz, self.cube_current_xyz)
            if dist <= self.attach_distance:
                self._attach_cube()
            else:
                self.get_logger().info(
                    f'Gripper closed but cube is too far '
                    f'(dist={dist:.3f}m > {self.attach_distance:.3f}m)'
                )

        elif gripper_just_opened and self.cube_attached:
            # Detach at current grasp_frame position
            grasp_xyz = self._get_grasp_frame_xyz()
            if grasp_xyz is not None:
                self._detach_cube(grasp_xyz)
            else:
                # Fallback: place at target
                self._detach_cube(self.place_target_xyz)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceSceneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
