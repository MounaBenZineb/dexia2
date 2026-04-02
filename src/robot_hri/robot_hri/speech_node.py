#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import pyttsx3
import queue
import threading

class SpeechNode(Node):
    def __init__(self):
        super().__init__('speech_node')
        
        self.msg_queue = queue.Queue()
        self.stop_event = threading.Event()
        
        self.subscription = self.create_subscription(
            String,
            'robot_voice',
            self.voice_callback,
            10)
            
        # Démarrer le thread dédié à la parole
        self.speech_thread = threading.Thread(target=self.speech_worker)
        self.speech_thread.start()
        
        self.get_logger().info('Nœud de synthèse vocale DeXia initialisé.')
        self.say("Bonjour, je suis DeXia, votre assistante robotique. Je suis prête à vous aider.")

    def voice_callback(self, msg):
        self.get_logger().info(f'Ajout à la file : "{msg.data}"')
        self.msg_queue.put(msg.data)

    def say(self, text):
        self.msg_queue.put(text)

    def speech_worker(self):
        # Initialiser l'engine dans le thread worker pour éviter les conflits
        engine = pyttsx3.init()
        engine.setProperty('rate', 150)
        
        voices = engine.getProperty('voices')
        # On cherche une voix française de qualité (souvent l'ID 'roa/fr')
        for voice in voices:
            if 'fr-fr' in voice.id.lower() or voice.id == 'roa/fr':
                engine.setProperty('voice', voice.id)
                break
        
        # Ajustement de la vitesse (plus naturel)
        engine.setProperty('rate', 145)
        # Ajustement du volume
        engine.setProperty('volume', 1.0)

        while not self.stop_event.is_set():
            try:
                # Attendre un message pendant 1s
                text = self.msg_queue.get(timeout=1.0)
                engine.say(text)
                engine.runAndWait()
                self.msg_queue.task_done()
            except queue.Empty:
                continue
            except Exception as e:
                self.get_logger().error(f"Erreur travailleur vocal : {e}")

    def destroy_node(self):
        self.stop_event.set()
        self.speech_thread.join(timeout=1.0)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SpeechNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()
