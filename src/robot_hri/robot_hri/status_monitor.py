#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Int32
from moveit_msgs.msg import MoveItErrorCodes

class StatusMonitor(Node):
    """
    Moniteur de l'état du robot pour les annonces vocales en temps réel.
    """
    def __init__(self):
        super().__init__('status_monitor')
        
        # Publishers pour le feedback vocal
        self.publisher_voice = self.create_publisher(String, 'robot_voice', 10)
        
        # Souscriptions aux indicateurs d'état (MTC ou MoveGroup)
        self.subscription_status = self.create_subscription(
            String,
            'robot_status',
            self.status_callback,
            10)
        
        # On définit des phrases types demandées par l'utilisateur
        self.phrases_map = {
            "init": "Initialisation du robot en cours",
            "detect": "Objet détecté avec succès",
            "plan": "Calcul de la planification de la trajectoire",
            "success": "Mission accomplie, tâche terminée",
            "failed": "Erreur lors de la planification ou de l'exécution",
            "pick": "Prise de l'objet en cours",
            "place": "Dépose de l'objet en cours"
        }
        
        self.get_logger().info('Moniteur d\'état initialisé. Ecoute sur /robot_status...')

    def status_callback(self, msg):
        status_code = msg.data.lower()
        if status_code in self.phrases_map:
            announcement = self.phrases_map[status_code]
            self.announce(announcement)
        else:
            # Si le texte est direct, on le dit tel quel
            self.announce(msg.data)

    def announce(self, text):
        announcement_msg = String()
        announcement_msg.data = text
        self.publisher_voice.publish(announcement_msg)
        self.get_logger().info(f'Statut envoyé pour annonce : {text}')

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
