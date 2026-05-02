import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest
from geometry_msgs.msg import PoseStamped
import math
import transforms3d.euler as euler

class IKTest(Node):
    def __init__(self):
        super().__init__('ik_test')
        self.cli = self.create_client(GetPositionIK, '/compute_ik')
        
    def test_ik(self):
        self.cli.wait_for_service()
        
        for p in range(0, 360, 45):
            for r in range(0, 360, 45):
                req = GetPositionIK.Request()
                req.ik_request.group_name = "arm"
                req.ik_request.ik_link_name = "grasp_frame"
                
                req.ik_request.pose_stamped.header.frame_id = "world"
                req.ik_request.pose_stamped.pose.position.x = 0.03
                req.ik_request.pose_stamped.pose.position.y = -0.35
                req.ik_request.pose_stamped.pose.position.z = 0.88
                
                q = euler.euler2quat(math.radians(r), math.radians(p), 0, 'sxyz')
                req.ik_request.pose_stamped.pose.orientation.w = q[0]
                req.ik_request.pose_stamped.pose.orientation.x = q[1]
                req.ik_request.pose_stamped.pose.orientation.y = q[2]
                req.ik_request.pose_stamped.pose.orientation.z = q[3]
                
                future = self.cli.call_async(req)
                rclpy.spin_until_future_complete(self, future)
                if future.result().error_code.val == 1:
                    print(f"SUCCESS with R={r}, P={p}")

def main():
    rclpy.init()
    node = IKTest()
    node.test_ik()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
