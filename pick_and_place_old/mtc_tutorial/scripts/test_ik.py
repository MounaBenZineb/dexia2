import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest
from geometry_msgs.msg import PoseStamped
import math

rclpy.init()
node = Node("test_ik")
client = node.create_client(GetPositionIK, '/compute_ik')
if not client.wait_for_service(timeout_sec=5.0):
    print("Service not available")
    exit(1)

req = GetPositionIK.Request()
req.ik_request.group_name = "arm"
req.ik_request.ik_link_name = "grasp_frame"

# target_pose
pose = PoseStamped()
pose.header.frame_id = "base_link"
pose.pose.position.x = 0.18
pose.pose.position.y = 0.0
pose.pose.position.z = 0.14
# RotX(Pi)
pose.pose.orientation.x = 1.0
pose.pose.orientation.y = 0.0
pose.pose.orientation.z = 0.0
pose.pose.orientation.w = 0.0

req.ik_request.pose_stamped = pose

# test with joint_1 = 0
req.ik_request.robot_state.joint_state.name = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
req.ik_request.robot_state.joint_state.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

future = client.call_async(req)
rclpy.spin_until_future_complete(node, future)
print("IK Result with j1=0:", future.result().error_code.val)

# test with joint_1 = -Pi/2
req.ik_request.robot_state.joint_state.position = [-math.pi/2, 0.0, 0.0, 0.0, 0.0, 0.0]
future = client.call_async(req)
rclpy.spin_until_future_complete(node, future)
print("IK Result with j1=-Pi/2:", future.result().error_code.val)

# try different rotations around Z (angle_delta)
for i in range(4):
    angle = i * math.pi/4
    # apply RotZ(angle) to RotX(Pi)
    # RotX(Pi) has Z down, Y left, X right.
    import tf_transformations
    q_x = tf_transformations.quaternion_about_axis(math.pi, (1,0,0))
    q_z = tf_transformations.quaternion_about_axis(angle, (0,0,1))
    q = tf_transformations.quaternion_multiply(q_z, q_x)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    req.ik_request.pose_stamped = pose
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future)
    print(f"IK Result with RotZ={angle}:", future.result().error_code.val)

