import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from geometry_msgs.msg import PoseStamped
import math

def main():
    rclpy.init()
    node = rclpy.create_node('ik_tester')
    cli = node.create_client(GetPositionIK, '/compute_ik')
    while not cli.wait_for_service(timeout_sec=1.0):
        print('Waiting for service...')
    
    req = GetPositionIK.Request()
    req.ik_request.group_name = "arm"
    req.ik_request.ik_link_name = "grasp_frame"
    req.ik_request.pose_stamped.header.frame_id = "world"
    
    # Target: Pick table center (X=0.24, Y=0.22, Z=0.15)
    req.ik_request.pose_stamped.pose.position.x = 0.24
    req.ik_request.pose_stamped.pose.position.y = 0.22
    req.ik_request.pose_stamped.pose.position.z = 0.15
    
    # Orientation: Top-down (Rx=180)
    # w=0, x=1, y=0, z=0
    req.ik_request.pose_stamped.pose.orientation.w = 0.0
    req.ik_request.pose_stamped.pose.orientation.x = 1.0
    req.ik_request.pose_stamped.pose.orientation.y = 0.0
    req.ik_request.pose_stamped.pose.orientation.z = 0.0
    
    print(f"Testing IK for: {req.ik_request.pose_stamped.pose.position}")
    future = cli.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    
    res = future.result()
    print(f"Result code: {res.error_code.val} (1=SUCCESS)")
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
