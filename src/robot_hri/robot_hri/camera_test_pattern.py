"""Test pattern publisher for /hand_camera_image (HRI scene demos, not hand teleop)."""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraTestPattern(Node):
    def __init__(self) -> None:
        super().__init__('hand_camera_sim')
        self._pub = self.create_publisher(Image, '/hand_camera_image', 10)
        self._timer = self.create_timer(0.5, self._publish_frame)
        self._frame = 0
        self._w, self._h = 320, 240
        self.get_logger().info('Publishing test pattern on /hand_camera_image')

    def _publish_frame(self) -> None:
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'grasp_frame'
        msg.height = self._h
        msg.width = self._w
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = self._w * 3
        phase = self._frame * 0.15
        data = bytearray(self._h * msg.step)
        for v in range(self._h):
            for u in range(self._w):
                i = (v * self._w + u) * 3
                data[i] = int(max(0, min(255, 90 + 80 * math.sin((u / 32.0) + phase))))
                data[i + 1] = int(max(0, min(255, 110 + 70 * math.sin((v / 24.0) + phase + 1.0))))
                data[i + 2] = int(max(0, min(255, 140 + 60 * math.sin(((u + v) / 40.0) + phase + 2.0))))
        msg.data = bytes(data)
        self._pub.publish(msg)
        self._frame += 1


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CameraTestPattern()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
