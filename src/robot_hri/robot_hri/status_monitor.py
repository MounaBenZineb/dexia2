#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class StatusMonitor(Node):
    """
    Moniteur d'état : traduit les messages /robot_status en logs ROS.
    """

    def __init__(self):
        super().__init__('status_monitor')

        self.subscription_status = self.create_subscription(
            String,
            'robot_status',
            self.status_callback,
            10,
        )

        self.phrases_map = {
            'init': 'Initialisation du robot en cours',
            'detect': 'Objet détecté avec succès',
            'plan': 'Calcul de la planification de la trajectoire',
            'success': 'Mission accomplie, tâche terminée',
            'failed': 'Erreur lors de la planification ou de l\'exécution',
            'pick': 'Prise de l\'objet en cours',
            'place': 'Dépose de l\'objet en cours',
        }

        self.get_logger().info("Moniteur d'état initialisé. Écoute sur /robot_status...")

    def status_callback(self, msg):
        status_code = msg.data.lower()
        if status_code in self.phrases_map:
            self.announce(self.phrases_map[status_code])
        else:
            self.announce(msg.data)

    def announce(self, text):
        self.get_logger().info(f'[statut] {text}')


def main(args=None):
    rclpy.init(args=args)
    node = StatusMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
