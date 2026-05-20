#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import cv2
import os
from PIL import Image

try:
    from google import genai
except ImportError:
    print("Veuillez installer le SDK Gemini: pip install -U google-genai")
    exit(1)

class GeminiVisionNode(Node):
    def __init__(self):
        super().__init__('gemini_vision_node')
        
        # Publisher pour déclencher la pipeline MTC C++ existante
        self.trigger_pub = self.create_publisher(String, '/trigger_pick_place', 10)
        
        # Subscriber pour recevoir les commandes en langage naturel
        self.cmd_sub = self.create_subscription(String, '/nl_command', self.command_callback, 10)
        
        # Initialisation du client Gemini (Utilisation de la clé fournie en fallback)
        api_key = os.environ.get("GOOGLE_API_KEY", "AIzaSyDLzJQ5jLxas_0X7hqimI-WShYwlBdpojQ")
        if not api_key:
            self.get_logger().error("⚠️ GOOGLE_API_KEY n'est pas définie dans l'environnement !")
            return
            
        self.client = genai.Client(api_key=api_key)
        
        # Le même catalogue que dans le code C++
        self.catalog = [
            "red_cylinder",
            "cube_red_1",
            "cylinder_green_2",
            "sphere_blue_3",
            "box_yellow_4",
            "cone_magenta_5"
        ]
        
        self.get_logger().info("🤖 Gemini Vision Node prêt !")
        self.get_logger().info("➡️ Envoyez des commandes sur /nl_command (ex: 'attrape la boule bleue')")
        
    def command_callback(self, msg):
        user_command = msg.data
        self.get_logger().info(f"🗣️ Commande reçue : '{user_command}'")
        
        # 1. Capturer l'image depuis la webcam (index 2)
        cap = cv2.VideoCapture(2)
        ret, frame = cap.read()
        cap.release()
        
        if not ret:
            self.get_logger().error("❌ Impossible de lire l'image depuis la webcam (index 2).")
            return
            
        # Sauvegarder temporairement pour PIL
        img_path = "/tmp/gemini_vision_frame.jpg"
        cv2.imwrite(img_path, frame)
        img = Image.open(img_path)
        
        # 2. Préparer le prompt pour Gemini Robotics-ER 1.6
        prompt = f"""
        Tu es un assistant robotique expert en vision.
        L'utilisateur a donné l'ordre suivant : "{user_command}"
        
        Voici l'image actuelle de la caméra du robot.
        Le robot peut attraper uniquement les objets suivants (catalogue) :
        {', '.join(self.catalog)}
        
        Analyse l'image et la demande de l'utilisateur. 
        Identifie quel objet du catalogue correspond à la demande (en te basant sur la forme et la couleur).
        
        IMPORTANT: Tu dois retourner UNIQUEMENT l'ID exact de l'objet (ex: cylinder_green_2).
        Ne mets pas de texte supplémentaire, pas de guillemets, pas de markdown.
        """
        
        self.get_logger().info("🧠 Analyse par Gemini Robotics-ER 1.6 en cours...")
        
        try:
            # 3. Appel à Gemini Vision
            response = self.client.models.generate_content(
                model="gemini-robotics-er-1.6-preview",
                contents=[img, prompt]
            )
            
            detected_id = response.text.strip()
            self.get_logger().info(f"👁️ Gemini a détecté/choisi : {detected_id}")
            
            # 4. Vérification et envoi à la pipeline MTC
            if detected_id in self.catalog:
                trigger_msg = String()
                trigger_msg.data = detected_id
                self.trigger_pub.publish(trigger_msg)
                self.get_logger().info(f"✅ Ordre envoyé à la pipeline MTC (Pick & Place) pour : {detected_id}")
            else:
                self.get_logger().error(f"❌ Gemini a retourné un ID invalide ou introuvable : {detected_id}")
                
        except Exception as e:
            self.get_logger().error(f"⚠️ Erreur de l'API Gemini : {e}")

def main(args=None):
    rclpy.init(args=args)
    node = GeminiVisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
