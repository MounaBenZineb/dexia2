import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest
from geometry_msgs.msg import PoseStamped
import sys

class IKTest(Node):
    def __init__(self):
        super().__init__('ik_test')
        self.cli = self.create_client(GetPositionIK, '/compute_ik')
        
    def test_ik(self):
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('waiting for IK service...')
            
        req = GetPositionIK.Request()
        req.ik_request.group_name = "arm"
        req.ik_request.ik_link_name = "grasp_frame"
        
        # Test a pose near the cylinder
        req.ik_request.pose_stamped.header.frame_id = "world"
        req.ik_request.pose_stamped.pose.position.x = 0.03
        req.ik_request.pose_stamped.pose.position.y = -0.30
        req.ik_request.pose_stamped.pose.position.z = 0.88
        
        # Horizontal orientation (assuming we just set it manually to see if ANY IK works)
        req.ik_request.pose_stamped.pose.orientation.w = 1.0
        req.ik_request.pose_stamped.pose.orientation.x = 0.0
        
        self.get_logger().info('Sending IK request...')
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            self.get_logger().info(f"IK Result error code: {future.result().error_code.val}")
            if future.result().error_code.val == 1:
                self.get_logger().info(f"IK SUCCESS!")
            else:
                self.get_logger().error(f"IK FAILED!")

def main():
    rclpy.init()
    node = IKTest()
    node.test_ik()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
