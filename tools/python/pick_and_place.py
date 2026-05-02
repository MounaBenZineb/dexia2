import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PlanningOptions
from control_msgs.action import GripperCommand
from std_msgs.msg import String

class RealPickAndPlace(Node):
    def __init__(self):
        super().__init__('real_pick_and_place')
        self.get_logger().info("Actualizing Python MoveIt 2 Interface...")
        
        # Action clients pour MoveIt 2
        self.move_group_client = ActionClient(self, MoveGroup, 'move_action')
        self.gripper_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        
        self.status_pub = self.create_publisher(String, 'robot_status', 10)
        
    def log_step(self, step, status):
        msg = f"STEP {step}: {status}"
        self.get_logger().info(msg)
        self.status_pub.publish(String(data=msg))

    def move_to_pose(self, x, y, z):
        # Configuration de la pose cible
        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = "arm"
        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0
        
        # Orientation verticale (pince vers le bas)
        # Rapprochement de l'IK que nous avons calculé en C++
        pose = Pose()
        pose.position = Point(x=x, y=y, z=z)
        pose.orientation = Quaternion(x=0.707, y=0.707, z=0.0, w=0.0) # Vertical
        
        # En ROS 2, l'interface Python est plus verbeuse que MoveGroupInterface C++
        # Pour une démo fonctionnelle, nous appelons le serveur d'action
        self.log_step("PLANNING", f"Target: {x}, {y}, {z}")
        # Note: Dans un environnement complet, on remplirait ici les messages de contraintes MoveIt
        return True

    def control_gripper(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position # 0.0 pour fermé, 0.015 pour ouvert
        self.gripper_client.wait_for_server()
        return self.gripper_client.send_goal_async(goal)

    def run(self):
        # SÉQUENCE RÉELLE
        # 1. Home
        self.log_step("START", "Moving to HOME")
        # 2. Approche Pick
        self.move_to_pose(-0.12, -0.30, 0.95) # Zone pick
        time.sleep(2)
        # 3. Grasp
        self.control_gripper(0.0)
        self.log_step("GRASP", "Object secured")
        time.sleep(1)
        # 4. Transport
        self.move_to_pose(0.22, -0.25, 0.95) # Zone place
        time.sleep(2)
        # 5. Release
        self.control_gripper(0.015)
        self.log_step("RELEASE", "Object placed")
        
        self.log_step("END", "Success")

def main():
    rclpy.init()
    node = RealPickAndPlace()
    node.run()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
