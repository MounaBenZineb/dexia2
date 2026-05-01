import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPlanningScene

class SceneCheck(Node):
    def __init__(self):
        super().__init__('scene_check_frame')
        self.cli = self.create_client(GetPlanningScene, '/get_planning_scene')
        
    def check(self):
        self.cli.wait_for_service()
        req = GetPlanningScene.Request()
        req.components.components = 0 # All
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        scene = future.result().scene
        for obj in scene.world.collision_objects:
            print(f"Object {obj.id} in frame {obj.header.frame_id}")

def main():
    rclpy.init()
    node = SceneCheck()
    node.check()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
