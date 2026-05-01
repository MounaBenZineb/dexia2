#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <franka_teleop/srv/plan_path.hpp>
#include <mutex>
#include <chrono>

class FrankaServoRelay : public rclcpp::Node {
public:
  FrankaServoRelay() : Node("franka_servo") {
    twist_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/servo_server/delta_twist_cmds", 10);
    service_ = this->create_service<franka_teleop::srv::PlanPath>(
      "robot_waypoints", std::bind(&FrankaServoRelay::waypoint_callback, this, std::placeholders::_1, std::placeholders::_2));
    
    // Period matches the publish_period in panda_simulated_config.yaml
    timer_ = this->create_wall_timer(std::chrono::milliseconds(34), std::bind(&FrankaServoRelay::timer_callback, this));
    
    RCLCPP_INFO(this->get_logger(), "Franka Servo Relay (Humble) started. Publishing to /servo_server/delta_twist_cmds");
  }

private:
  void waypoint_callback(const std::shared_ptr<franka_teleop::srv::PlanPath::Request> request,
                         std::shared_ptr<franka_teleop::srv::PlanPath::Response>) {
    std::lock_guard<std::mutex> lock(mutex_);
    linear_x_ = request->waypoint.pose.position.x;
    linear_y_ = request->waypoint.pose.position.y;
    linear_z_ = request->waypoint.pose.position.z;
    if (request->angles.size() >= 3) {
      angular_x_ = request->angles[0];
      angular_y_ = request->angles[1];
      angular_z_ = request->angles[2];
    }
  }

  void timer_callback() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto msg = geometry_msgs::msg::TwistStamped();
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "panda_link0"; 
    
    // Original logic: the displacement was applied every loop.
    // We convert it to a velocity (displacement/dt) for MoveIt Servo.
    double dt = 0.034;
    msg.twist.linear.x = linear_x_ / dt;
    msg.twist.linear.y = linear_y_ / dt;
    msg.twist.linear.z = linear_z_ / dt;
    msg.twist.angular.x = angular_x_ / dt;
    msg.twist.angular.y = angular_y_ / dt;
    msg.twist.angular.z = angular_z_ / dt;
    
    twist_pub_->publish(msg);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Service<franka_teleop::srv::PlanPath>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex mutex_;
  double linear_x_ = 0, linear_y_ = 0, linear_z_ = 0;
  double angular_x_ = 0, angular_y_ = 0, angular_z_ = 0;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FrankaServoRelay>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
