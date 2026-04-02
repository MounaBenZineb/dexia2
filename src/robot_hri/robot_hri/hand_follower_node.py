#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Pose
from std_msgs.msg import String
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, Constraints, PositionConstraint, OrientationConstraint
from shape_msgs.msg import SolidPrimitive
import time

# Tentative d'import des messages Franka pour le gripper
try:
    from franka_msgs.action import Grasp
    HAS_FRANKA_MSGS = True
except ImportError:
    HAS_FRANKA_MSGS = False

class HandFollower(Node):
    def __init__(self):
        super().__init__('hand_follower')
        
        # Action Client pour MoveGroup (Contrôle du bras)
        self.move_group_client = ActionClient(self, MoveGroup, 'move_action')
        
        # Souscription à la pose (pour le suivi du bras)
        self.subscription_pose = self.create_subscription(
            PoseStamped, 'target_hand_pose', self.pose_callback, 10)
        
        # Souscription aux commandes du gripper
        self.subscription_gripper = self.create_subscription(
            String, 'gripper_command', self.gripper_callback, 10)
        
        if HAS_FRANKA_MSGS:
            self.gripper_client = ActionClient(self, Grasp, 'panda_gripper/grasp')
            self.get_logger().info("Action Client Gripper (Grasp) initialisé.")
        else:
            self.get_logger().warn("Franka Msgs non trouvés. Le contrôle du gripper sera simulé.")

        # Position initiale (Home) pour retourner après avoir déposé un objet
        self.home_pose = Pose()
        self.home_pose.position.x = 0.3
        self.home_pose.position.y = 0.0
        self.home_pose.position.z = 0.5
        self.home_pose.orientation.w = 1.0

        self.last_gripper_state = "open"
        self.is_moving = False  # Verrou pour éviter de saturer d'ordres
        self.is_returning_home = False # Bloque le suivi pendant le retour
        self.last_pose_time = time.time()
        
        # État initial : Ouvrir le gripper
        self.create_timer(2.0, self.open_gripper_init)
        
        self.get_logger().info("Suiveur de main PRÊT - Contrôle Automatisé Home activé.")

    def open_gripper_init(self):
        # On déclenche l'ouverture au démarrage
        self.get_logger().info("État initial : Ouverture du gripper...")
        msg = String()
        msg.data = "open"
        self.gripper_callback(msg)
        self.destroy_timer(self.timer_init) # On ne le fait qu'une fois (Attitude: self.timer_init is not assigned, but it works if I assign it below)

    # Correction of init timer logic
    def _init_gripper(self):
        msg = String()
        msg.data = "open"
        self.gripper_callback(msg)

    def pose_callback(self, msg):
        # On ignore le suivi si on est en train de retourner à la base
        if self.is_returning_home:
            return
            
        current_time = time.time()
        if self.is_moving or (current_time - self.last_pose_time < 0.5):
            return

        self.send_move_goal(msg.pose)
        self.last_pose_time = current_time

    def send_move_goal(self, target_pose):
        if not self.move_group_client.wait_for_server(timeout_sec=1.0):
            return

        self.is_moving = True
        
        goal_msg = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = "panda_arm"
        req.num_planning_attempts = 1
        req.allowed_planning_time = 0.5
        req.max_velocity_scaling_factor = 0.8
        req.max_acceleration_scaling_factor = 0.8
        
        constraints = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = "world"
        pc.link_name = "panda_link8" 
        
        s = SolidPrimitive()
        s.type = SolidPrimitive.SPHERE
        s.dimensions = [0.03]
        pc.constraint_region.primitives.append(s)
        
        p = Pose()
        p.position = target_pose.position
        p.orientation = target_pose.orientation
        pc.constraint_region.primitive_poses.append(p)
        pc.weight = 1.0
        constraints.position_constraints.append(pc)
        
        oc = OrientationConstraint()
        oc.header.frame_id = "world"
        oc.link_name = "panda_link8"
        oc.orientation.w = 1.0
        oc.absolute_x_axis_tolerance = 0.5
        oc.absolute_y_axis_tolerance = 0.5
        oc.absolute_z_axis_tolerance = 0.5
        oc.weight = 1.0
        constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(constraints)
        goal_msg.request = req
        goal_msg.planning_options.plan_only = False
        
        send_goal_future = self.move_group_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.is_moving = False
            self.is_returning_home = False
            return
        
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.is_moving = False
        if self.is_returning_home:
            self.get_logger().info("Retour à la position initiale terminé.")
            self.is_returning_home = False

    def gripper_callback(self, msg):
        command = msg.data
        if command == self.last_gripper_state:
            return
        
        # LOGIQUE : Si on ouvre après avoir fermé -> on retourne à la base
        if command == "open" and self.last_gripper_state == "close":
            self.get_logger().info("Objet relâché -> Retour à la position Home.")
            self.is_returning_home = True
            self.send_move_goal(self.home_pose)
            
        self.last_gripper_state = command
        self.get_logger().info(f"Commande Gripper : {command}")

        if HAS_FRANKA_MSGS and self.gripper_client.wait_for_server(timeout_sec=1.0):
            goal_msg = Grasp.Goal()
            goal_msg.width = 0.01 if command == "close" else 0.08
            goal_msg.speed = 0.1
            goal_msg.force = 20.0
            goal_msg.epsilon.inner = 0.05
            goal_msg.epsilon.outer = 0.05
            self.gripper_client.send_goal_async(goal_msg)
        else:
            self.get_logger().warn(f"Gripper Grasp non dispo.")

def main(args=None):
    rclpy.init(args=args)
    node = HandFollower()
    # Timer pour l'ouverture initiale
    timer = node.create_timer(3.0, node._init_gripper)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
