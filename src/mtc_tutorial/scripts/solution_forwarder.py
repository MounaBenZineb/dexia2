#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from moveit_task_constructor_msgs.msg import Solution
from trajectory_msgs.msg import JointTrajectory

class SolutionForwarder(Node):
    def __init__(self):
        super().__init__('solution_forwarder')
        
        # S'abonne à la solution complète publiée par MTC
        self.sub = self.create_subscription(
            Solution,
            '/solution',
            self.solution_callback,
            10
        )
        
        # Publie directement vers le fake controller
        self.pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10
        )
        self.get_logger().info('Solution forwarder: PRET a bouger physiquement le robot_state_publisher !')

    def solution_callback(self, msg: Solution):
        self.get_logger().info('Solution MTC recu! Extraction de la trajectoire pour le mouvement physique...')
        
        full_traj = JointTrajectory()
        first = True
        
        # Parcourir chaque etape de la solution formatee
        for subtraj in msg.sub_trajectory:
            if subtraj.trajectory and subtraj.trajectory.joint_trajectory.points:
                traj = subtraj.trajectory.joint_trajectory
                if first:
                    full_traj.joint_names = traj.joint_names
                    first = False
                
                # Ajouter les points continument
                for point in traj.points:
                    full_traj.points.append(point)
        
        if not first:
            self.get_logger().info(f'Envoi d une trajectoire de {len(full_traj.points)} points a /arm_controller/joint_trajectory')
            # Envoyer directement au controleur du bras
            self.pub.publish(full_traj)

def main(args=None):
    rclpy.init(args=args)
    node = SolutionForwarder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
