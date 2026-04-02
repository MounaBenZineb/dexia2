from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Noeud de synthèse vocale (offline)
        Node(
            package='robot_hri',
            executable='speech_node',
            name='speech_node',
            output='screen'
        ),
        
        # Noeud Gemini Intelligence
        Node(
            package='robot_hri',
            executable='gemini_node',
            name='gemini_node',
            output='screen'
        ),
        
        # Moniteur de statut pour annonces vocales
        Node(
            package='robot_hri',
            executable='status_monitor',
            name='status_monitor',
            output='screen'
        ),
        
        # Noeud d'écoute vocale (Microphone)
        Node(
            package='robot_hri',
            executable='voice_listener',
            name='voice_listener',
            output='screen'
        ),
        
        # On peut aussi lancer une instance de rosbridge_suite si on veut un dashboard web
        # Node(
        #     package='rosbridge_server',
        #     executable='rosbridge_websocket',
        #     output='screen'
        # )
    ])
