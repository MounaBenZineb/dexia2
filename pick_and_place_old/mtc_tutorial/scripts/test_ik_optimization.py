import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, PositionConstraint, OrientationConstraint, Constraints
from geometry_msgs.msg import PoseStamped, Point, Quaternion
import math

rclpy.init()
node = Node("test_ik_opt")
client = node.create_client(GetPositionIK, '/compute_ik')
client.wait_for_service()

req = GetPositionIK.Request()
req.ik_request.group_name = "arm"
req.ik_request.ik_link_name = "grasp_frame"
req.ik_request.avoid_collisions = False

# We want to use constraints instead of exact pose to allow free rotation around Z
# But wait, GetPositionIK with constraints requires a different setup?
# Actually, we can just sample 360 angles and see if any work.
pose = PoseStamped()
pose.header.frame_id = "base_link"
pose.pose.position.x = 0.18
pose.pose.position.y = 0.0
pose.pose.position.z = 0.14

import tf_transformations
q_x = tf_transformations.quaternion_about_axis(math.pi, (1,0,0))

success = False
for i in range(360):
    angle = math.radians(i)
    q_z = tf_transformations.quaternion_about_axis(angle, (0,0,1))
    q = tf_transformations.quaternion_multiply(q_z, q_x)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    
    req.ik_request.pose_stamped = pose
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    res = future.result()
    if res.error_code.val == 1: # SUCCESS
        print(f"SUCCESS at angle {i} deg!")
        success = True
        break

if not success:
    print("Failed to find any IK solution for 360 degrees.")
