import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class HandCameraSim(Node):
    def __init__(self):
        super().__init__("hand_camera_sim")
        self.publisher = self.create_publisher(Image, "/hand_camera_image", 10)
        self.timer = self.create_timer(0.5, self.publish_frame)
        self.frame = 0
        self.width = 320
        self.height = 240
        self.get_logger().info("Publishing simulated hand camera frames on /hand_camera_image")

    def publish_frame(self):
        image = Image()
        image.header.stamp = self.get_clock().now().to_msg()
        image.header.frame_id = "grasp_frame"
        image.height = self.height
        image.width = self.width
        image.encoding = "rgb8"
        image.is_bigendian = 0
        image.step = self.width * 3

        data = bytearray(self.height * image.step)
        phase = self.frame * 0.15
        for v in range(self.height):
            for u in range(self.width):
                idx = (v * self.width + u) * 3
                r = int(90 + 80 * math.sin((u / 32.0) + phase))
                g = int(110 + 70 * math.sin((v / 24.0) + phase + 1.0))
                b = int(140 + 60 * math.sin(((u + v) / 40.0) + phase + 2.0))
                data[idx] = max(0, min(255, r))
                data[idx + 1] = max(0, min(255, g))
                data[idx + 2] = max(0, min(255, b))

        image.data = bytes(data)
        self.publisher.publish(image)
        self.frame += 1


def main(args=None):
    rclpy.init(args=args)
    node = HandCameraSim()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
