#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import speech_recognition as sr

class VoiceListenerNode(Node):
    def __init__(self):
        super().__init__('voice_listener')
        self.publisher_ = self.create_publisher(String, 'hri_command', 10)
        
        # Initialisation de la reconnaissance vocale
        self.recognizer = sr.Recognizer()
        self.microphone = sr.Microphone()
        
        # Ajustement au bruit ambiant
        with self.microphone as source:
            self.get_logger().info("Ajustement au bruit ambiant... Patientez...")
            self.recognizer.adjust_for_ambient_noise(source, duration=1)
        
        self.get_logger().info("Microphone prêt ! Vous pouvez parler.")
        
        # Timer pour écouter en boucle
        self.create_timer(0.1, self.listen_loop)

    def listen_loop(self):
        with self.microphone as source:
            try:
                self.get_logger().info("Écoute...")
                audio = self.recognizer.listen(source, timeout=2, phrase_time_limit=5)
                
                # Reconnaissance via Google (nécessite internet)
                # Note: On peut utiliser 'sphinx' pour du offline mais c'est moins précis
                text = self.recognizer.recognize_google(audio, language="fr-FR")
                
                self.get_logger().info(f"Vous avez dit : {text}")
                
                msg = String()
                msg.data = text
                self.publisher_.publish(msg)
                
            except sr.WaitTimeoutError:
                pass
            except sr.UnknownValueError:
                self.get_logger().warn("Google Speech n'a pas compris l'audio")
            except sr.RequestError as e:
                self.get_logger().error(f"Erreur service Google Speech; {e}")
            except Exception as e:
                self.get_logger().error(f"Erreur microphone : {e}")

def main(args=None):
    rclpy.init(args=args)
    node = VoiceListenerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
