import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class PipelineTester(Node):
    def __init__(self):
        super().__init__('pipeline_tester')
        self.sub = self.create_subscription(String, 'robot_status', self.callback, 10)
        self.completed_steps = []
        
    def callback(self, msg):
        self.get_logger().info(f"REC: {msg.data}")
        self.completed_steps.append(msg.data)

def main():
    rclpy.init()
    tester = PipelineTester()
    # On attend les messages pendant 30s
    start_time = rclpy.clock.Clock().now()
    while (rclpy.clock.Clock().now() - start_time).nanoseconds < 30e9:
        rclpy.spin_once(tester, timeout_sec=1.0)
        if "PIPELINE: SUCCESS" in str(tester.completed_steps):
            print("PIPELINE TEST: PASSED ✅")
            break
    else:
        print("PIPELINE TEST: FAILED ❌ (Timeout)")
    rclpy.shutdown()

if __name__ == '__main__':
    main()
