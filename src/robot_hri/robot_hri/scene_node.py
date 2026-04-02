import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, PlanningScene, ObjectColor
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
from std_msgs.msg import ColorRGBA
from builtin_interfaces.msg import Time
import time

class SceneNode(Node):
    def __init__(self):
        super().__init__('scene_setup_node')
        self.publisher = self.create_publisher(CollisionObject, 'collision_object', 10)
        self.color_publisher = self.create_publisher(PlanningScene, 'planning_scene', 10)
        self.timer = self.create_timer(2.0, self.add_objects)
        self.get_logger().info("Scene Setup Node ready. Zero-stamps enabled.")

    def add_objects(self):
        # We'll publish every 2s for better chance of catching move_group
        zero_time = Time(sec=0, nanosec=0)
        
        colors_map = {
            "red": [1.0, 0.0, 0.0, 1.0],
            "blue": [0.0, 0.0, 1.0, 1.0],
            "yellow": [1.0, 1.0, 0.0, 1.0],
            "green": [0.0, 1.0, 0.0, 1.0]
        }
        
        types = [
            ("circle", "red"), ("box", "blue"), ("cylinder", "yellow"), ("triangle", "green"),
            ("circle", "blue"), ("box", "red"), ("cylinder", "green"), ("circle", "yellow")
        ]

        scene = PlanningScene()
        scene.is_diff = True

        for i, (shape, color_name) in enumerate(types):
            obj = CollisionObject()
            obj.id = f"{shape}_{color_name}_{i}"
            obj.header.frame_id = "world"
            obj.header.stamp = zero_time
            
            primitive = SolidPrimitive()
            if shape == "circle":
                primitive.type = SolidPrimitive.SPHERE
                primitive.dimensions = [0.035]
            elif shape == "cylinder":
                primitive.type = SolidPrimitive.CYLINDER
                primitive.dimensions = [0.1, 0.02]
            elif shape == "triangle":
                primitive.type = SolidPrimitive.CONE
                primitive.dimensions = [0.08, 0.04]
            else: # box
                primitive.type = SolidPrimitive.BOX
                primitive.dimensions = [0.05, 0.05, 0.05]
            
            obj.primitives.append(primitive)
            
            pose = Pose()
            pose.position.x = 0.45 + (i // 4) * 0.15
            pose.position.y = -0.3 + (i % 4) * 0.15
            
            if shape == "circle": pose.position.z = 0.045
            elif shape == "cylinder": pose.position.z = 0.06
            elif shape == "triangle": pose.position.z = 0.05
            else: pose.position.z = 0.035
            
            pose.orientation.w = 1.0
            obj.primitive_poses.append(pose)
            obj.operation = CollisionObject.ADD
            
            self.publisher.publish(obj)
            
            c = colors_map[color_name]
            obj_color = ObjectColor()
            obj_color.id = obj.id
            obj_color.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=c[3])
            scene.object_colors.append(obj_color)

        self.color_publisher.publish(scene)
        # self.get_logger().info(f"Published {len(types)} CollisionObjects with zero stamp.")

def main(args=None):
    rclpy.init(args=args)
    node = SceneNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
