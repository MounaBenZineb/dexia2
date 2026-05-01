import cv2 as cv
import numpy as np

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class WebcamCameraNode(Node):
    def __init__(self):
        super().__init__("handcv_webcam_camera")

        self.declare_parameter("camera_index", 0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30.0)
        self.declare_parameter("depth_mm", 500.0)
        self.declare_parameter("frame_id", "camera_link")

        self.camera_index = int(self.get_parameter("camera_index").value)
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = float(self.get_parameter("fps").value)
        self.depth_mm = float(self.get_parameter("depth_mm").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        self.bridge = CvBridge()
        self.color_pub = self.create_publisher(Image, "/camera/color/image_raw", 10)
        self.depth_pub = self.create_publisher(Image, "/camera/aligned_depth_to_color/image_raw", 10)

        self.cap = cv.VideoCapture(self.camera_index)
        self.cap.set(cv.CAP_PROP_FRAME_WIDTH, float(self.width))
        self.cap.set(cv.CAP_PROP_FRAME_HEIGHT, float(self.height))
        self.cap.set(cv.CAP_PROP_FPS, float(self.fps))

        self.read_fail_count = 0
        period = 1.0 / max(self.fps, 1.0)
        self.timer = self.create_timer(period, self.timer_callback)

        if self.cap.isOpened():
            self.get_logger().info(
                f"Webcam fallback active on /dev/video{self.camera_index}, publishing /camera/color/image_raw"
            )
        else:
            self.get_logger().error(
                f"Failed to open webcam index {self.camera_index}. Check camera permission/device."
            )

    def timer_callback(self):
        if not self.cap.isOpened():
            return

        ok, frame_bgr = self.cap.read()
        if not ok or frame_bgr is None:
            self.read_fail_count += 1
            if self.read_fail_count % 30 == 1:
                self.get_logger().warn("Webcam frame capture failed.")
            return

        self.read_fail_count = 0

        frame_rgb = cv.cvtColor(frame_bgr, cv.COLOR_BGR2RGB)
        h, w = frame_rgb.shape[:2]
        depth = np.full((h, w), self.depth_mm, dtype=np.float32)

        stamp = self.get_clock().now().to_msg()

        color_msg = self.bridge.cv2_to_imgmsg(frame_rgb, encoding="rgb8")
        color_msg.header.stamp = stamp
        color_msg.header.frame_id = self.frame_id

        depth_msg = self.bridge.cv2_to_imgmsg(depth, encoding="32FC1")
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.frame_id

        self.color_pub.publish(color_msg)
        self.depth_pub.publish(depth_msg)

    def destroy_node(self):
        if hasattr(self, "cap") and self.cap is not None and self.cap.isOpened():
            self.cap.release()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = WebcamCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
