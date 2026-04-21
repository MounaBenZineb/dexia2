#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time
import os

# Tentative d'import de l'API Google Gemini
try:
    import google.generativeai as genai
    HAS_GENAI = True
except ImportError:
    HAS_GENAI = False

class GeminiNode(Node):
    def __init__(self):
        super().__init__('gemini_node')
        self.publisher_voice = self.create_publisher(String, 'robot_voice', 10)
        self.publisher_trigger = self.create_publisher(String, 'trigger_pick_place', 10)
        self.subscription_command = self.create_subscription(String, 'hri_command', self.command_callback, 10)
        
        # Configuration du modèle Gemini Robotics-ER 1.5
        # Note: 'gemini-1.5-flash' est recommandé pour la rapidité.
        # Vous pouvez aussi utiliser 'gemini-robotics-er-1.5-preview' si votre clé y a accès.
        self.model_name = "gemini-1.5-flash" 

        self.api_key = os.environ.get("GEMINI_API_KEY", "")
        
        if HAS_GENAI and self.api_key:
            genai.configure(api_key=self.api_key)
            self.model = genai.GenerativeModel(self.model_name)
            self.get_logger().info(f'DEXIA GEMINI NODE: Mode IA Activé avec {self.model_name}')
        else:
            self.get_logger().warn('DEXIA GEMINI NODE: IA désactivée (SDK manquant ou Clé non trouvée). Utilisation du mode mots-clés local.')

    def command_callback(self, msg):
        command = msg.data.lower()
        self.get_logger().info(f'RECEIVED COMMAND: "{command}"')
        
        if HAS_GENAI and self.api_key:
            self.process_with_ai(command)
        else:
            self.process_with_keywords(command)

    def process_with_ai(self, command):
        prompt = f"""
        Tu es l'intelligence 'Gemini Robotics-ER v1.5' contrôlant un bras robotique Franka Panda.
        Ta tâche est d'analyser l'ordre de l'utilisateur et de renvoyer UNIQUEMENT le résultat au format :
        FORME|COULEUR|DIRECTION
        Exemples de formes : circle, box, cylinder, triangle.
        Exemples de couleurs : red, blue, green, yellow, all.
        Exemples de directions : left, right.
        
        Ordre : "{command}"
        """
        try:
            response = self.model.generate_content(prompt)
            result = response.text.strip().lower()
            if "|" in result:
                self.get_logger().info(f"AI ANALYSIS RESULT: {result}")
                self.publish_result(result)
                self.announce(f"Analyse IA terminée. Je vais m'occuper de : {result}")
            else:
                self.get_logger().warn(f"Réponse IA inattendue : {result}. Basculement sur mots-clés.")
                self.process_with_keywords(command)
        except Exception as e:
            self.get_logger().error(f"Erreur API Gemini : {e}")
            self.process_with_keywords(command)

    def process_with_keywords(self, command):
        """Logique locale de secours (keyword detection)"""
        # Forme
        shape = "all"
        if any(x in command for x in ["cercle", "rond", "sphere", "balle"]): shape = "circle"
        elif any(x in command for x in ["carre", "boite", "cube", "box", "rectangle"]): shape = "box"
        elif any(x in command for x in ["triangle", "cone"]): shape = "triangle"
        elif any(x in command for x in ["cylindre", "tube"]): shape = "cylinder"
        
        # Couleur
        color = "any"
        if "rouge" in command: color = "red"
        elif "bleu" in command: color = "blue"
        elif "jaune" in command: color = "yellow"
        elif "vert" in command: color = "green"
        
        # Direction
        direction = "right"
        if any(x in command for x in ["gauche", "left"]): direction = "left"

        self.publish_result(f"{shape}|{color}|{direction}")
        self.announce(f"Mots-clés détectés : tri de l'objet {shape} {color} vers la {direction}.")

    def publish_result(self, result):
        trigger_msg = String()
        trigger_msg.data = result
        self.publisher_trigger.publish(trigger_msg)

    def announce(self, text):
        msg = String()
        msg.data = text
        self.publisher_voice.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GeminiNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
