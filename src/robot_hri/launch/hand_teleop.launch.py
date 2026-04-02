from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Noeud de capture caméra et détection de gestures (MediaPipe)
        Node(
            package='robot_hri',
            executable='hand_teleop_node',
            name='hand_teleop_node',
            output='screen'
        ),
        
        # Noeud de suivi (Bridge entre Gesture et MoveIt)
        Node(
            package='robot_hri',
            executable='hand_follower_node',
            name='hand_follower_node',
            output='screen'
        )
    ])
