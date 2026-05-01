#!/usr/bin/env python3
"""Publish a simple test cube collision object into the MoveIt planning scene."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, ObjectColor, PlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA


class TestCubeSceneNode(Node):
    def __init__(self) -> None:
        super().__init__('test_cube_scene_node')

        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('cube_id', 'teleop_test_cube')
        self.declare_parameter('cube_size_xyz', [0.05, 0.05, 0.05])
        self.declare_parameter('cube_pose_xyz', [0.26, 0.0, 0.055])
        self.declare_parameter('cube_rgba', [0.95, 0.35, 0.1, 0.95])
        self.declare_parameter('publish_period_sec', 1.5)
        self.declare_parameter('max_publish_count', 5)

        self.frame_id = str(self.get_parameter('frame_id').value)
        self.cube_id = str(self.get_parameter('cube_id').value)
        self.cube_size_xyz = [float(v) for v in self.get_parameter('cube_size_xyz').value]
        self.cube_pose_xyz = [float(v) for v in self.get_parameter('cube_pose_xyz').value]
        self.cube_rgba = [float(v) for v in self.get_parameter('cube_rgba').value]
        self.publish_period_sec = max(0.3, float(self.get_parameter('publish_period_sec').value))
        self.max_publish_count = max(1, int(self.get_parameter('max_publish_count').value))

        self.scene_pub = self.create_publisher(PlanningScene, 'planning_scene', 10)
        self.publish_count = 0
        self.timer = self.create_timer(self.publish_period_sec, self.publish_scene)

        self.get_logger().info(
            f'Test cube node ready: id={self.cube_id}, '
            f'pose={self.cube_pose_xyz}, size={self.cube_size_xyz}'
        )

    def publish_scene(self) -> None:
        scene = PlanningScene()
        scene.is_diff = True
        # Populate minimal valid joint state to avoid "Found empty JointState message" errors in MoveIt
        scene.robot_state.joint_state.header.stamp = self.get_clock().now().to_msg()
        scene.robot_state.joint_state.name = ["joint_1"]
        scene.robot_state.joint_state.position = [0.0]

        cube = CollisionObject()
        cube.id = self.cube_id
        cube.header.frame_id = self.frame_id
        cube.operation = CollisionObject.ADD

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [
            max(0.005, self.cube_size_xyz[0]),
            max(0.005, self.cube_size_xyz[1]),
            max(0.005, self.cube_size_xyz[2]),
        ]
        cube.primitives.append(primitive)

        pose = Pose()
        pose.position.x = self.cube_pose_xyz[0]
        pose.position.y = self.cube_pose_xyz[1]
        pose.position.z = self.cube_pose_xyz[2]
        pose.orientation.w = 1.0
        cube.primitive_poses.append(pose)

        scene.world.collision_objects.append(cube)

        color = ObjectColor()
        color.id = self.cube_id
        color.color = ColorRGBA(
            r=self.cube_rgba[0],
            g=self.cube_rgba[1],
            b=self.cube_rgba[2],
            a=self.cube_rgba[3],
        )
        scene.object_colors.append(color)

        self.scene_pub.publish(scene)
        self.publish_count += 1
        self.get_logger().info(
            f'Test cube published ({self.publish_count}/{self.max_publish_count})'
        )
        if self.publish_count >= self.max_publish_count:
            self.timer.cancel()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TestCubeSceneNode()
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
