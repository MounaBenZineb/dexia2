#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <future>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <rclcpp/rclcpp.hpp>
#ifdef DEXIA_HAVE_ROS_GZ_INTERFACES
#include <ros_gz_interfaces/msg/entity.hpp>
#include <ros_gz_interfaces/srv/set_entity_pose.hpp>
#endif
#include <sensor_msgs/msg/joint_state.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif
#if __has_include(<tf2_ros/buffer.hpp>)
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#endif
#include <Eigen/Geometry>
#include "mtc_tutorial/tcp_ik_frame.hpp"

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);
  ~MTCTaskNode();

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

  void doTask();

  bool setupPlanningScene();

private:
  // Compose an MTC task from a series of stages.
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_trajectory_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_trajectory_pub_;

  std::string world_frame_;
  std::string arm_group_name_;
  std::string hand_group_name_;
  std::string hand_frame_;
  std::string arm_home_pose_;
  std::string hand_open_pose_;
  std::string hand_close_pose_;
  std::string execution_mode_;

  double object_x_;
  double object_y_;
  double object_z_;
  double place_x_;
  double place_y_;
  double place_z_;
  double object_size_;
  std::string object_shape_;
  double object_radius_;
  double object_height_;
  double grasp_offset_x_;
  double grasp_offset_y_;
  double grasp_offset_z_;
  double approach_min_;
  double approach_max_;
  double lift_min_;
  double lift_max_;
  double retreat_min_;
  double retreat_max_;
  double cartesian_step_size_;
  double jump_threshold_;
  double direct_pick_yaw_;
  double direct_place_yaw_;
  int max_solutions_;

  bool refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model);
  Eigen::Isometry3d tcpInParentIsometryForIk();
  std::string tcpParentLinkForIk() const;
  void startGazeboObjectFollower();
  void stopGazeboObjectFollower();
  void gazeboObjectFollowerLoop();
  bool sendGazeboObjectPose(const geometry_msgs::msg::Pose& pose);
  bool sendGazeboObjectPoseViaIgn(const geometry_msgs::msg::Pose& pose);
  void publishJointTrajectory(const rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr& pub,
                              const std::vector<std::string>& names,
                              const std::vector<double>& positions,
                              double seconds);
  void runDirectPickPlaceDemo();

  std::string tcp_tool_frame_;
  bool tcp_tool_frame_required_{ false };
  bool tcp_warn_nonfixed_{ true };
  std::string tcp_parent_link_;
  Eigen::Isometry3d tcp_parent_T_tcp_{ Eigen::Isometry3d::Identity() };
  bool tcp_cache_ready_{ false };
  bool tcp_logged_once_{ false };

  bool enable_gazebo_physical_attach_{ true };
  std::string gazebo_object_name_{ "red_cylinder" };
  std::string gazebo_world_name_{ "default" };
  std::string gazebo_attach_link_{ "attach_frame" };
  double gazebo_attach_distance_threshold_{ 0.0 };
  double gazebo_close_threshold_{ 0.018 };
  double gazebo_open_threshold_{ 0.005 };
  double gazebo_follow_rate_hz_{ 30.0 };
  std::atomic_bool gazebo_force_attach_{ false };
  std::atomic_bool gazebo_attached_{ false };

#ifdef DEXIA_HAVE_ROS_GZ_INTERFACES
  rclcpp::Client<ros_gz_interfaces::srv::SetEntityPose>::SharedPtr gazebo_set_pose_client_;
#endif
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::thread gazebo_follow_thread_;
  std::atomic_bool gazebo_follow_stop_{ false };
  std::mutex joint_state_mutex_;
  double joint7_left_pos_{ 0.002 };
  double joint7_right_pos_{ 0.002 };
  bool have_joint7_left_{ false };
  bool have_joint7_right_{ false };
};

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
  const auto get_string = [this](const std::string& key, const std::string& fallback) {
    if (node_->has_parameter(key)) {
      return node_->get_parameter(key).as_string();
    }
    return node_->declare_parameter<std::string>(key, fallback);
  };
  const auto get_double = [this](const std::string& key, double fallback) {
    if (node_->has_parameter(key)) {
      return node_->get_parameter(key).as_double();
    }
    return node_->declare_parameter<double>(key, fallback);
  };
  const auto get_int = [this](const std::string& key, int fallback) {
    if (node_->has_parameter(key)) {
      return node_->get_parameter(key).as_int();
    }
    return node_->declare_parameter<int>(key, fallback);
  };
  const auto get_bool = [this](const std::string& key, bool fallback) {
    if (node_->has_parameter(key)) {
      return node_->get_parameter(key).as_bool();
    }
    return node_->declare_parameter<bool>(key, fallback);
  };

  world_frame_ = get_string("world_frame", "base_link");
  arm_group_name_ = get_string("arm_group", "arm");
  hand_group_name_ = get_string("gripper_group", "gripper");
  hand_frame_ = get_string("eef_link", "grasp_frame");
  arm_home_pose_ = get_string("arm_home_pose", "home");
  hand_open_pose_ = get_string("gripper_open_pose", "open");
  hand_close_pose_ = get_string("gripper_close_pose", "close");
  execution_mode_ = get_string("execution_mode", "direct");

  object_x_ = get_double("object_x", 0.30);
  object_y_ = get_double("object_y", 0.12);
  object_z_ = get_double("object_z", 0.0525);
  place_x_ = get_double("place_x", 0.30);
  place_y_ = get_double("place_y", -0.15);
  place_z_ = get_double("place_z", 0.0525);

  object_size_ = get_double("object_size", 0.015);
  object_shape_ = get_string("object_shape", "box");
  object_radius_ = get_double("object_radius", 0.02);
  object_height_ = get_double("object_height", 0.04);
  // Grasp target offset in the gripper local frame (x,y,z).
  grasp_offset_x_ = get_double("grasp_offset_x", 0.0);
  grasp_offset_y_ = get_double("grasp_offset_y", 0.0);
  grasp_offset_z_ = get_double("grasp_offset_z", 0.0);
  approach_min_ = get_double("approach_min", 0.04);
  approach_max_ = get_double("approach_max", 0.12);
  lift_min_ = get_double("lift_min", 0.04);
  lift_max_ = get_double("lift_max", 0.12);
  retreat_min_ = get_double("retreat_min", 0.04);
  retreat_max_ = get_double("retreat_max", 0.12);
  cartesian_step_size_ = get_double("cartesian_step_size", 0.001);
  jump_threshold_ = get_double("jump_threshold", 0.0);
  direct_pick_yaw_ = get_double("direct_pick_yaw", 0.0);
  direct_place_yaw_ = get_double("direct_place_yaw", -0.85);
  max_solutions_ = get_int("max_solutions", 5);

  tcp_tool_frame_ = get_string("tcp_tool_frame", "");
  tcp_tool_frame_required_ = get_bool("tcp_tool_frame_required", false);
  tcp_warn_nonfixed_ = get_bool("tcp_warn_if_joint_not_fixed", true);

  enable_gazebo_physical_attach_ = get_bool("enable_gazebo_physical_attach", true);
  gazebo_object_name_ = get_string("gazebo_object_name", "red_cylinder");
  gazebo_world_name_ = get_string("gazebo_world_name", "default");
  gazebo_attach_link_ = get_string("gazebo_attach_link", "attach_frame");
  gazebo_attach_distance_threshold_ = get_double("gazebo_attach_distance_threshold", 0.02);
  gazebo_close_threshold_ = get_double("gazebo_close_threshold", 0.018);
  gazebo_open_threshold_ = get_double("gazebo_open_threshold", 0.0195);
  gazebo_follow_rate_hz_ = get_double("gazebo_follow_rate_hz", 30.0);

#ifdef DEXIA_HAVE_ROS_GZ_INTERFACES
  const std::string set_pose_service = "/world/" + gazebo_world_name_ + "/set_pose";
  gazebo_set_pose_client_ = node_->create_client<ros_gz_interfaces::srv::SetEntityPose>(set_pose_service);
#endif

  joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(50),
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          if (msg->name[i] == "joint_7_left") {
            std::lock_guard<std::mutex> lock(joint_state_mutex_);
            joint7_left_pos_ = msg->position[i];
            have_joint7_left_ = true;
          } else if (msg->name[i] == "joint_7_right") {
            std::lock_guard<std::mutex> lock(joint_state_mutex_);
            joint7_right_pos_ = msg->position[i];
            have_joint7_right_ = true;
          }
        }
      });

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
  arm_trajectory_pub_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/arm_controller/joint_trajectory", rclcpp::QoS(10));
  gripper_trajectory_pub_ = node_->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/gripper_controller/joint_trajectory", rclcpp::QoS(10));
}

MTCTaskNode::~MTCTaskNode()
{
  stopGazeboObjectFollower();
}

bool MTCTaskNode::refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model) {
  if (tcp_tool_frame_required_ && tcp_tool_frame_.empty()) {
    RCLCPP_ERROR(LOGGER,
                 "tcp_tool_frame_required:=true mais tcp_tool_frame est vide — definir le lien TCP URDF.");
    tcp_cache_ready_ = false;
    return false;
  }
  const std::string tool = mtc_tutorial::resolveTcpToolFrame(tcp_tool_frame_, hand_frame_);
  const auto r = mtc_tutorial::getTcpTransformForIkTipFrameFromDefaultState(model, tool, hand_frame_);
  if (!r.ok) {
    RCLCPP_ERROR(LOGGER, "getTcpTransformForIkTipFrameFromDefaultState('%s', tip='%s'): %s", tool.c_str(),
                 hand_frame_.c_str(), r.error.c_str());
    tcp_cache_ready_ = false;
    return false;
  }
  std::string w;
  if (tcp_warn_nonfixed_ && !mtc_tutorial::tcpParentJointIsFixed(model, tool, &w)) {
    RCLCPP_WARN(LOGGER, "TCP '%s': %s — parent→TCP = FK à l’état défaut SRDF.", tool.c_str(), w.c_str());
  }
  tcp_parent_link_ = r.parent_link;
  tcp_parent_T_tcp_ = r.parent_T_tcp;
  tcp_cache_ready_ = true;
  if (!tcp_logged_once_) {
    tcp_logged_once_ = true;
    const Eigen::AngleAxisd aa(r.parent_T_tcp.linear());
    RCLCPP_INFO(LOGGER, "TCP (URDF): tool=%s parent=%s t=(%.6f,%.6f,%.6f) rot_angle=%.6f rad", tool.c_str(),
                tcp_parent_link_.c_str(), r.parent_T_tcp.translation().x(), r.parent_T_tcp.translation().y(),
                r.parent_T_tcp.translation().z(), aa.angle());
  }
  return true;
}

Eigen::Isometry3d MTCTaskNode::tcpInParentIsometryForIk() {
  if (!tcp_cache_ready_) {
    throw std::logic_error("tcpInParentIsometryForIk: cache TCP invalide.");
  }
  return tcp_parent_T_tcp_;
}

std::string MTCTaskNode::tcpParentLinkForIk() const {
  if (!tcp_cache_ready_) {
    throw std::logic_error("tcpParentLinkForIk: cache TCP invalide.");
  }
  return tcp_parent_link_;
}

void MTCTaskNode::startGazeboObjectFollower()
{
  if (!enable_gazebo_physical_attach_) {
    return;
  }

  stopGazeboObjectFollower();
  gazebo_follow_stop_.store(false);
  gazebo_follow_thread_ = std::thread([this]() { gazeboObjectFollowerLoop(); });
}

void MTCTaskNode::stopGazeboObjectFollower()
{
  gazebo_follow_stop_.store(true);
  if (gazebo_follow_thread_.joinable()) {
    gazebo_follow_thread_.join();
  }
}

bool MTCTaskNode::sendGazeboObjectPose(const geometry_msgs::msg::Pose& pose)
{
#ifdef DEXIA_HAVE_ROS_GZ_INTERFACES
  if (gazebo_set_pose_client_ && gazebo_set_pose_client_->service_is_ready()) {
    const auto try_send = [this, &pose](uint8_t entity_type) -> bool {
      auto req = std::make_shared<ros_gz_interfaces::srv::SetEntityPose::Request>();
      req->entity.name = gazebo_object_name_;
      req->entity.type = entity_type;
      req->pose = pose;

      auto future = gazebo_set_pose_client_->async_send_request(req);
      const auto status = future.wait_for(std::chrono::milliseconds(80));
      if (status != std::future_status::ready) {
        return false;
      }
      return future.get()->success;
    };

    if (try_send(ros_gz_interfaces::msg::Entity::MODEL)) {
      return true;
    }
    if (try_send(ros_gz_interfaces::msg::Entity::NONE)) {
      return true;
    }
    if (try_send(ros_gz_interfaces::msg::Entity::LINK)) {
      return true;
    }
  }
#endif
  return sendGazeboObjectPoseViaIgn(pose);
}

bool MTCTaskNode::sendGazeboObjectPoseViaIgn(const geometry_msgs::msg::Pose& pose)
{
  std::ostringstream req;
  req << std::fixed << std::setprecision(6)
      << "name: \"" << gazebo_object_name_ << "\" "
      << "position { x: " << pose.position.x
      << " y: " << pose.position.y
      << " z: " << pose.position.z << " } "
      << "orientation { x: " << pose.orientation.x
      << " y: " << pose.orientation.y
      << " z: " << pose.orientation.z
      << " w: " << pose.orientation.w << " }";

  std::ostringstream cmd;
  cmd << "ign service -s /world/" << gazebo_world_name_ << "/set_pose "
      << "--reqtype ign_msgs.Pose --reptype ign_msgs.Boolean --timeout 1000 "
      << "--req '" << req.str() << "' >/dev/null 2>&1";

  return std::system(cmd.str().c_str()) == 0;
}

void MTCTaskNode::publishJointTrajectory(
    const rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr& pub,
    const std::vector<std::string>& names,
    const std::vector<double>& positions,
    double seconds)
{
  trajectory_msgs::msg::JointTrajectory msg;
  msg.header.stamp = node_->now() + rclcpp::Duration::from_seconds(0.1);
  msg.joint_names = names;

  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = positions;
  point.time_from_start = rclcpp::Duration::from_seconds(seconds);
  msg.points.push_back(point);

  // Publish a few times so late controller subscriptions catch the command.
  for (int i = 0; i < 3 && rclcpp::ok(); ++i) {
    pub->publish(msg);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
  }
}

void MTCTaskNode::runDirectPickPlaceDemo()
{
  const std::vector<std::string> arm_joints = {
    "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"
  };
  const std::vector<std::string> gripper_joints = { "joint_7_left", "joint_7_right" };

  RCLCPP_WARN(LOGGER, "Using direct controller pick-place mode with precise IK centering on the object.");
  std::this_thread::sleep_for(std::chrono::seconds(2));
  gazebo_force_attach_.store(false);

  const auto move_object = [this](const geometry_msgs::msg::Pose& pose, const std::string& label) {
    if (sendGazeboObjectPose(pose)) {
      RCLCPP_INFO(LOGGER, "Gazebo object pose command succeeded: %s", label.c_str());
    } else {
      RCLCPP_ERROR(LOGGER, "Gazebo object pose command failed: %s", label.c_str());
    }
  };

  const auto make_guided_pose = [](double x, double y, double z) {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;

    Eigen::Matrix3d rotation;
    rotation << 1.0, 0.0, 0.0,
                0.0, 0.0, -1.0,
                0.0, 1.0, 0.0;
    const Eigen::Quaterniond orientation(rotation);
    pose.orientation.x = orientation.x();
    pose.orientation.y = orientation.y();
    pose.orientation.z = orientation.z();
    pose.orientation.w = orientation.w();
    return pose;
  };

  const auto make_guided_pick_pose = [&make_guided_pose](double x, double y, double z) {
    return make_guided_pose(x, y, z);
  };

  const auto make_guided_pose_with_yaw = [&make_guided_pose](double x, double y, double z, double yaw) {
    (void) yaw;
    return make_guided_pose(x, y, z);
  };

  const auto run_scripted_joint_fallback = [this, &arm_joints, &gripper_joints]() {
    RCLCPP_WARN(LOGGER, "Precise IK direct pick failed, falling back to scripted joint sequence.");

    publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.02, 0.02}, 1.0);
    std::this_thread::sleep_for(std::chrono::seconds(1));

    publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_pick_yaw_, -0.25, 0.65, 0.0, -0.35, 0.0}, 3.0);
    std::this_thread::sleep_for(std::chrono::seconds(3));

    publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_pick_yaw_, -0.20, 0.98, 0.22, -0.92, -0.25}, 2.0);
    std::this_thread::sleep_for(std::chrono::seconds(2));

    publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_pick_yaw_, -0.10, 1.18, 0.38, -1.10, -0.55}, 1.2);
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));

    publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.002, 0.002}, 1.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    gazebo_force_attach_.store(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(1100));

    publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_pick_yaw_, -0.02, 1.26, 0.46, -1.18, -0.68}, 0.8);
    std::this_thread::sleep_for(std::chrono::milliseconds(800));
  };

  geometry_msgs::msg::Pose object_pose;
  object_pose.position.x = object_x_;
  object_pose.position.y = object_y_;
  object_pose.position.z = object_z_;
  object_pose.orientation.w = 1.0;
  move_object(object_pose, "reset at pick");

  publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.02, 0.02}, 1.0);
  std::this_thread::sleep_for(std::chrono::seconds(1));

  mtc::Task ik_probe;
  ik_probe.loadRobotModel(node_);
  const moveit::core::RobotModelConstPtr model = ik_probe.getRobotModel();
  const moveit::core::JointModelGroup* arm_jmg = model ? model->getJointModelGroup(arm_group_name_) : nullptr;
  if (!model || !arm_jmg || !model->getLinkModel(hand_frame_)) {
    RCLCPP_ERROR(LOGGER, "Direct precise IK unavailable (model=%s arm_group=%s hand_frame=%s)",
                 model ? "ok" : "missing", arm_jmg ? "ok" : "missing",
                 model && model->getLinkModel(hand_frame_) ? "ok" : "missing");
    run_scripted_joint_fallback();
  } else {
    const double desired_pick_yaw = std::clamp(std::atan2(object_y_, object_x_), -1.57079633, 1.57079633);
    const double object_half_height = (object_shape_ == "cylinder") ? 0.5 * object_height_ : 0.5 * object_size_;
    const double pick_clearance = std::max(0.08, object_half_height + 0.02);
    const double lift_clearance = std::max(0.12, object_half_height + 0.06);

    const auto named_state_seed = [&model, arm_jmg](const std::string& state_name, double yaw_override) {
      moveit::core::RobotState state(model);
      state.setToDefaultValues();
      state.setToDefaultValues(arm_jmg, state_name);
      std::vector<double> values;
      state.copyJointGroupPositions(arm_jmg, values);
      if (!values.empty()) {
        values.front() = yaw_override;
      }
      return values;
    };

    const auto solve_ik = [&](const geometry_msgs::msg::Pose& target_pose,
                              const std::vector<std::vector<double>>& seeds,
                              const std::string& label,
                              std::vector<double>* solution_out,
                              double* score_out) {
      const auto hand_link = model->getLinkModel(hand_frame_);
      const auto wrist_link = model->getLinkModel("link_6");
      std::vector<double> best_solution;
      double best_score = -std::numeric_limits<double>::infinity();
      bool found = false;
      std::vector<double> best_front_solution;
      double best_front_score = -std::numeric_limits<double>::infinity();
      bool found_front = false;
      std::mt19937 rng(static_cast<uint32_t>(
          std::hash<std::string>{}(label) ^ static_cast<size_t>(std::llround(target_pose.position.x * 1000.0))));
      std::uniform_real_distribution<double> yaw_jitter(-0.35, 0.35);

      Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
      target.translation() = Eigen::Vector3d(target_pose.position.x, target_pose.position.y, target_pose.position.z);
      const Eigen::Quaterniond orientation(target_pose.orientation.w, target_pose.orientation.x,
                                           target_pose.orientation.y, target_pose.orientation.z);
      target.linear() = orientation.normalized().toRotationMatrix();
      std::vector<Eigen::Isometry3d> target_variants;
      for (const double tilt_rad : {0.0, -0.25, 0.25, -0.45, 0.45}) {
        Eigen::Isometry3d variant = target;
        variant.linear() =
            target.linear() * Eigen::AngleAxisd(tilt_rad, Eigen::Vector3d::UnitX()).toRotationMatrix();
        target_variants.push_back(variant);
      }
      const Eigen::Vector3d desired_x = target.linear().col(0).normalized();
      const Eigen::Vector3d desired_y = target.linear().col(1).normalized();
      const Eigen::Vector3d desired_z = target.linear().col(2).normalized();
      const double desired_yaw = std::clamp(std::atan2(target_pose.position.y, target_pose.position.x),
                                            -1.57079633, 1.57079633);

      const auto try_candidate = [&](moveit::core::RobotState& state, const char* origin, size_t attempt_index) {
        for (size_t variant_index = 0; variant_index < target_variants.size(); ++variant_index) {
          moveit::core::RobotState candidate(state);
          if (!candidate.setFromIK(arm_jmg, target_variants[variant_index], hand_frame_, 0.12)) {
            continue;
          }
          candidate.update();
          std::vector<double> joint_values;
          candidate.copyJointGroupPositions(arm_jmg, joint_values);

          const Eigen::Isometry3d grasp_tf = candidate.getGlobalLinkTransform(hand_link);
          const Eigen::Vector3d z_axis = grasp_tf.linear().col(2).normalized();
          const Eigen::Vector3d x_axis = grasp_tf.linear().col(0).normalized();
          const Eigen::Vector3d y_axis = grasp_tf.linear().col(1).normalized();
          double score = 0.0;
          score += 4.0 * x_axis.dot(desired_x);
          score += 6.0 * y_axis.dot(desired_y);
          score += 7.0 * z_axis.dot(desired_z);
          double yaw_error = 0.0;
          if (!joint_values.empty()) {
            yaw_error = std::abs(joint_values.front() - desired_yaw);
            score -= 6.0 * yaw_error;
          }
          if (wrist_link) {
            const Eigen::Isometry3d wrist_tf = candidate.getGlobalLinkTransform(wrist_link);
            Eigen::Vector3d wrist_to_grasp = grasp_tf.translation() - wrist_tf.translation();
            if (wrist_to_grasp.norm() > 1e-6) {
              wrist_to_grasp.normalize();
              Eigen::Vector3d target_radial(target_pose.position.x, target_pose.position.y, 0.0);
              if (target_radial.norm() > 1e-6) {
                target_radial.normalize();
                score += 2.0 * wrist_to_grasp.dot(target_radial);
              }
            }
          }
          if (!seeds.empty()) {
            double best_seed_distance = std::numeric_limits<double>::infinity();
            for (const auto& seed : seeds) {
              if (seed.size() != joint_values.size()) {
                continue;
              }
              double distance_to_seed = 0.0;
              for (size_t i = 0; i < joint_values.size(); ++i) {
                distance_to_seed += std::abs(joint_values[i] - seed[i]);
              }
              best_seed_distance = std::min(best_seed_distance, distance_to_seed);
            }
            if (std::isfinite(best_seed_distance)) {
              score -= 0.45 * best_seed_distance;
            }
          }

          const auto& active_joints = arm_jmg->getActiveJointModels();
          for (size_t i = 0; i < joint_values.size() && i < active_joints.size(); ++i) {
            const auto& bounds = active_joints[i]->getVariableBounds()[0];
            const double lo = bounds.min_position_;
            const double hi = bounds.max_position_;
            if (!std::isfinite(lo) || !std::isfinite(hi) || hi <= lo) {
              continue;
            }
            const double center = 0.5 * (lo + hi);
            const double half_range = 0.5 * (hi - lo);
            const double normalized = std::abs(joint_values[i] - center) / std::max(half_range, 1e-6);
            score -= 0.35 * normalized * normalized;
            const double margin = 0.12 * (hi - lo);
            if ((joint_values[i] - lo) < margin || (hi - joint_values[i]) < margin) {
              score -= 1.25;
            }
          }

          const bool improved_any = score > best_score;
          const bool improved_front = yaw_error <= 0.60 && score > best_front_score;

          if (improved_any) {
            best_score = score;
            best_solution = joint_values;
            found = true;
          }
          if (improved_front) {
            best_front_score = score;
            best_front_solution = joint_values;
            found_front = true;
          }
          if (improved_any || improved_front) {
            RCLCPP_INFO(LOGGER,
                        "Direct IK candidate '%s' (%s #%zu, variant %zu): score=%.3f yaw_err=%.3f j=[%.3f %.3f %.3f %.3f %.3f %.3f]",
                        label.c_str(), origin, attempt_index + 1, variant_index + 1, score, yaw_error,
                        joint_values.size() > 0 ? joint_values[0] : 0.0,
                        joint_values.size() > 1 ? joint_values[1] : 0.0,
                        joint_values.size() > 2 ? joint_values[2] : 0.0,
                        joint_values.size() > 3 ? joint_values[3] : 0.0,
                        joint_values.size() > 4 ? joint_values[4] : 0.0,
                        joint_values.size() > 5 ? joint_values[5] : 0.0);
          }
        }
      };

      for (size_t attempt = 0; attempt < seeds.size(); ++attempt) {
        moveit::core::RobotState state(model);
        state.setToDefaultValues();
        if (!seeds[attempt].empty()) {
          state.setJointGroupPositions(arm_jmg, seeds[attempt]);
        }
        state.update();
        try_candidate(state, "seed", attempt);
      }

      for (size_t attempt = 0; attempt < 24; ++attempt) {
        moveit::core::RobotState state(model);
        state.setToRandomPositions(arm_jmg);
        std::vector<double> guess;
        state.copyJointGroupPositions(arm_jmg, guess);
        if (!guess.empty()) {
          guess.front() = std::clamp(desired_yaw + yaw_jitter(rng), -1.57079633, 1.57079633);
          state.setJointGroupPositions(arm_jmg, guess);
        }
        state.update();
        try_candidate(state, "random", attempt);
      }

      if (found) {
        *solution_out = found_front ? best_front_solution : best_solution;
        if (score_out) {
          *score_out = found_front ? best_front_score : best_score;
        }
        RCLCPP_INFO(LOGGER,
                    "Direct IK selected '%s' with %s score %.3f at grasp_frame=(%.3f, %.3f, %.3f)",
                    label.c_str(),
                    found_front ? "front-facing" : "fallback",
                    found_front ? best_front_score : best_score,
                    target_pose.position.x, target_pose.position.y, target_pose.position.z);
        return true;
      }

      RCLCPP_ERROR(LOGGER, "Direct IK failed for '%s' at grasp_frame=(%.3f, %.3f, %.3f)",
                   label.c_str(), target_pose.position.x, target_pose.position.y, target_pose.position.z);
      if (score_out) {
        *score_out = -std::numeric_limits<double>::infinity();
      }
      return false;
    };

    const std::vector<double> scripted_pick_seed{
      desired_pick_yaw, -0.10, 1.18, 0.38, -1.10, -0.55
    };

    struct DirectPlanCandidate
    {
      bool valid{ false };
      bool have_precise_place{ false };
      double total_score{ -std::numeric_limits<double>::infinity() };
      std::vector<double> pick_pregrasp_joints;
      std::vector<double> pick_grasp_joints;
      std::vector<double> lift_joints;
      std::vector<double> place_pregrasp_joints;
      std::vector<double> place_release_joints;
      std::vector<double> place_retreat_joints;
      geometry_msgs::msg::Pose pick_pregrasp_pose;
      geometry_msgs::msg::Pose pick_grasp_pose;
      geometry_msgs::msg::Pose place_pregrasp_pose;
      geometry_msgs::msg::Pose place_release_pose;
      geometry_msgs::msg::Pose place_retreat_pose;
    };

    DirectPlanCandidate best_plan;
    const std::vector<double> yaw_round_bias{ -0.10, 0.0, 0.10 };

    for (size_t round = 0; round < yaw_round_bias.size(); ++round) {
      DirectPlanCandidate candidate;
      const double round_pick_yaw =
          std::clamp(desired_pick_yaw + yaw_round_bias[round], -1.57079633, 1.57079633);
      const double round_place_yaw =
          std::clamp(direct_place_yaw_ + yaw_round_bias[round], -1.57079633, 1.57079633);

      candidate.pick_pregrasp_pose = make_guided_pick_pose(object_x_, object_y_, object_z_ + pick_clearance);
      candidate.pick_grasp_pose = make_guided_pick_pose(object_x_, object_y_, object_z_);
      const geometry_msgs::msg::Pose lift_pose =
          make_guided_pick_pose(object_x_, object_y_, object_z_ + lift_clearance);

      candidate.place_pregrasp_pose =
          make_guided_pose_with_yaw(place_x_, place_y_, place_z_ + lift_clearance, round_place_yaw);
      candidate.place_release_pose =
          make_guided_pose_with_yaw(place_x_, place_y_, place_z_, round_place_yaw);
      candidate.place_retreat_pose =
          make_guided_pose_with_yaw(place_x_, place_y_, place_z_ + pick_clearance, round_place_yaw);

      double s_pick_pre = 0.0;
      double s_pick_grasp = 0.0;
      double s_pick_lift = 0.0;
      const bool have_precise_pick =
          solve_ik(candidate.pick_pregrasp_pose,
                   { scripted_pick_seed, named_state_seed("pregrasp_front", round_pick_yaw),
                     named_state_seed(arm_home_pose_, round_pick_yaw) },
                   "pick pregrasp r" + std::to_string(round + 1), &candidate.pick_pregrasp_joints, &s_pick_pre) &&
          solve_ik(candidate.pick_grasp_pose, { candidate.pick_pregrasp_joints, scripted_pick_seed },
                   "pick grasp r" + std::to_string(round + 1), &candidate.pick_grasp_joints, &s_pick_grasp) &&
          solve_ik(lift_pose, { candidate.pick_grasp_joints, candidate.pick_pregrasp_joints },
                   "pick lift r" + std::to_string(round + 1), &candidate.lift_joints, &s_pick_lift);

      if (!have_precise_pick) {
        RCLCPP_WARN(LOGGER, "Direct round %zu/3 rejected (pick IK failed)", round + 1);
        continue;
      }

      const std::vector<double> home_joints = named_state_seed(arm_home_pose_, 0.0);
      double s_place_pre = 0.0;
      double s_place_rel = 0.0;
      double s_place_ret = 0.0;
      candidate.have_precise_place =
          solve_ik(candidate.place_pregrasp_pose,
                   { candidate.lift_joints, named_state_seed("pregrasp_front", round_place_yaw), home_joints },
                   "place pregrasp r" + std::to_string(round + 1), &candidate.place_pregrasp_joints, &s_place_pre) &&
          solve_ik(candidate.place_release_pose, { candidate.place_pregrasp_joints, candidate.lift_joints },
                   "place release r" + std::to_string(round + 1), &candidate.place_release_joints, &s_place_rel) &&
          solve_ik(candidate.place_retreat_pose, { candidate.place_release_joints, candidate.place_pregrasp_joints },
                   "place retreat r" + std::to_string(round + 1), &candidate.place_retreat_joints, &s_place_ret);

      candidate.total_score = s_pick_pre + s_pick_grasp + s_pick_lift;
      if (candidate.have_precise_place) {
        candidate.total_score += s_place_pre + s_place_rel + s_place_ret;
      } else {
        candidate.total_score -= 2.0;
      }
      candidate.valid = true;

      RCLCPP_INFO(LOGGER, "Direct round %zu/3 score=%.3f place=%s",
                  round + 1, candidate.total_score, candidate.have_precise_place ? "precise" : "fallback");

      if (!best_plan.valid || candidate.total_score > best_plan.total_score) {
        best_plan = candidate;
      }
    }

    if (!best_plan.valid) {
      run_scripted_joint_fallback();
    } else {
      std::vector<double> pick_pregrasp_joints = best_plan.pick_pregrasp_joints;
      std::vector<double> pick_grasp_joints = best_plan.pick_grasp_joints;
      std::vector<double> lift_joints = best_plan.lift_joints;
      std::vector<double> place_pregrasp_joints = best_plan.place_pregrasp_joints;
      std::vector<double> place_release_joints = best_plan.place_release_joints;
      std::vector<double> place_retreat_joints = best_plan.place_retreat_joints;
      const bool have_precise_place = best_plan.have_precise_place;
      const geometry_msgs::msg::Pose pick_pregrasp_pose = best_plan.pick_pregrasp_pose;
      const geometry_msgs::msg::Pose pick_grasp_pose = best_plan.pick_grasp_pose;
      const std::vector<double> home_joints = named_state_seed(arm_home_pose_, 0.0);

      const auto micro_align_xy_before_grasp =
          [&](std::vector<double>* grasp_joints_io, const std::vector<double>& pregrasp_joints) {
            if (!grasp_joints_io || grasp_joints_io->empty()) {
              return;
            }

            const std::vector<std::pair<double, double>> xy_offsets = {
              {0.0, 0.0}, {0.003, 0.0}, {-0.003, 0.0}, {0.0, 0.003}, {0.0, -0.003}
            };

            std::vector<double> best_joints = *grasp_joints_io;
            double best_score = -std::numeric_limits<double>::infinity();
            bool found = false;

            for (const auto& [dx, dy] : xy_offsets) {
              geometry_msgs::msg::Pose p = make_guided_pick_pose(object_x_ + dx, object_y_ + dy, object_z_);
              std::vector<double> candidate;
              double score = -std::numeric_limits<double>::infinity();
              const bool ok = solve_ik(
                  p,
                  { *grasp_joints_io, pregrasp_joints, scripted_pick_seed },
                  "micro align xy",
                  &candidate,
                  &score);
              if (ok && score > best_score) {
                best_score = score;
                best_joints = candidate;
                found = true;
              }
            }

            if (!found) {
              RCLCPP_WARN(LOGGER, "Micro-align XY: no better IK found, keeping current grasp pose");
              return;
            }

            RCLCPP_INFO(LOGGER, "Micro-align XY: applying best correction score=%.3f", best_score);
            publishJointTrajectory(arm_trajectory_pub_, arm_joints, best_joints, 0.8);
            std::this_thread::sleep_for(std::chrono::milliseconds(900));
            *grasp_joints_io = best_joints;
          };

      RCLCPP_INFO(LOGGER,
                  "Direct precise pick targets (best of 3): pregrasp=(%.3f, %.3f, %.3f) grasp=(%.3f, %.3f, %.3f)",
                  pick_pregrasp_pose.position.x, pick_pregrasp_pose.position.y, pick_pregrasp_pose.position.z,
                  pick_grasp_pose.position.x, pick_grasp_pose.position.y, pick_grasp_pose.position.z);

      // FORCE OPEN HAND AT START
      publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.002, 0.002}, 1.0);
      std::this_thread::sleep_for(std::chrono::seconds(1));

      publishJointTrajectory(arm_trajectory_pub_, arm_joints, pick_pregrasp_joints, 3.0);
      std::this_thread::sleep_for(std::chrono::seconds(3));

      publishJointTrajectory(arm_trajectory_pub_, arm_joints, pick_grasp_joints, 1.8);
      std::this_thread::sleep_for(std::chrono::milliseconds(1800));

      // Micro alignment XY before closing the fingers:
      // this recenters grasp_frame on the object in simulation.
      micro_align_xy_before_grasp(&pick_grasp_joints, pick_pregrasp_joints);

      publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.02, 0.02}, 1.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      gazebo_force_attach_.store(true);
      std::this_thread::sleep_for(std::chrono::milliseconds(1200));

      // Reassert the grasp pose once the fingers are closing so Gazebo sees the TCP
      // centered on the cylinder during the attach check.
      publishJointTrajectory(arm_trajectory_pub_, arm_joints, pick_grasp_joints, 0.8);
      std::this_thread::sleep_for(std::chrono::milliseconds(900));

      bool attached_after_precise_grasp = false;
      for (int i = 0; i < 120 && rclcpp::ok(); ++i) {
        if (gazebo_attached_.load()) {
          attached_after_precise_grasp = true;
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      if (!attached_after_precise_grasp) {
        gazebo_force_attach_.store(false);
        RCLCPP_ERROR(LOGGER, "Direct precise pick aborted: gripper centered on object but Gazebo did not attach it");
        publishJointTrajectory(arm_trajectory_pub_, arm_joints, pick_pregrasp_joints, 1.4);
        std::this_thread::sleep_for(std::chrono::milliseconds(1400));
        publishJointTrajectory(arm_trajectory_pub_, arm_joints, home_joints, 3.0);
        std::this_thread::sleep_for(std::chrono::seconds(3));
        return;
      }

      publishJointTrajectory(arm_trajectory_pub_, arm_joints, lift_joints, 1.4);
      std::this_thread::sleep_for(std::chrono::milliseconds(1400));

      if (have_precise_place) {
        publishJointTrajectory(arm_trajectory_pub_, arm_joints, place_pregrasp_joints, 3.0);
        std::this_thread::sleep_for(std::chrono::seconds(3));

        publishJointTrajectory(arm_trajectory_pub_, arm_joints, place_release_joints, 1.8);
        std::this_thread::sleep_for(std::chrono::milliseconds(1800));
      } else {
        RCLCPP_WARN(LOGGER, "Precise place IK failed, using the previous carry / place fallback.");
        publishJointTrajectory(arm_trajectory_pub_, arm_joints, {desired_pick_yaw, -0.25, 0.65, 0.0, -0.35, 0.0}, 2.0);
        std::this_thread::sleep_for(std::chrono::seconds(2));

        publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_place_yaw_, -0.35, 0.80, 0.0, -0.45, 0.0}, 4.0);
        std::this_thread::sleep_for(std::chrono::seconds(4));
      }

      gazebo_force_attach_.store(false);
      publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.002, 0.002}, 1.0);
      std::this_thread::sleep_for(std::chrono::seconds(1));

      geometry_msgs::msg::Pose placed_pose;
      placed_pose.position.x = place_x_;
      placed_pose.position.y = place_y_;
      placed_pose.position.z = place_z_;
      placed_pose.orientation.w = 1.0;
      move_object(placed_pose, "release at place");

      if (have_precise_place) {
        publishJointTrajectory(arm_trajectory_pub_, arm_joints, place_retreat_joints, 1.5);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
      }

      publishJointTrajectory(arm_trajectory_pub_, arm_joints, home_joints, 3.0);
      std::this_thread::sleep_for(std::chrono::seconds(3));
      RCLCPP_INFO(LOGGER, "Direct precise pick-place finished.");
      return;
    }
  }

  bool attached_after_grasp = false;
  for (int i = 0; i < 80 && rclcpp::ok(); ++i) {
    if (gazebo_attached_.load()) {
      attached_after_grasp = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (!attached_after_grasp) {
    gazebo_force_attach_.store(false);
    RCLCPP_ERROR(LOGGER, "Direct pick aborted: gripper never physically attached to the object");
    publishJointTrajectory(arm_trajectory_pub_, arm_joints, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 3.0);
    std::this_thread::sleep_for(std::chrono::seconds(3));
    return;
  }

  publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_pick_yaw_, -0.25, 0.65, 0.0, -0.35, 0.0}, 2.0);
  std::this_thread::sleep_for(std::chrono::seconds(2));

  publishJointTrajectory(arm_trajectory_pub_, arm_joints, {direct_place_yaw_, -0.35, 0.80, 0.0, -0.45, 0.0}, 4.0);
  std::this_thread::sleep_for(std::chrono::seconds(4));

  gazebo_force_attach_.store(false);
  publishJointTrajectory(gripper_trajectory_pub_, gripper_joints, {0.002, 0.002}, 1.0);
  std::this_thread::sleep_for(std::chrono::seconds(1));

  geometry_msgs::msg::Pose placed_pose;
  placed_pose.position.x = place_x_;
  placed_pose.position.y = place_y_;
  placed_pose.position.z = object_z_;
  placed_pose.orientation.w = 1.0;
  move_object(placed_pose, "release at place");

  publishJointTrajectory(arm_trajectory_pub_, arm_joints, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 3.0);
  std::this_thread::sleep_for(std::chrono::seconds(3));
  RCLCPP_INFO(LOGGER, "Direct pick-place fallback finished.");
}

void MTCTaskNode::gazeboObjectFollowerLoop()
{
  const auto sleep_ms = std::chrono::milliseconds(
      std::max(5, static_cast<int>(1000.0 / std::max(1.0, gazebo_follow_rate_hz_))));

  const std::string set_pose_service = "/world/" + gazebo_world_name_ + "/set_pose";
  RCLCPP_INFO(LOGGER, "Gazebo physical attach monitor: object='%s' service='%s' link='%s'",
              gazebo_object_name_.c_str(), set_pose_service.c_str(), gazebo_attach_link_.c_str());
  RCLCPP_INFO(LOGGER, "Gazebo attach thresholds: close<=%.4f open>=%.4f distance<=%.4f",
              gazebo_close_threshold_, gazebo_open_threshold_, gazebo_attach_distance_threshold_);

  bool attached_physically = false;
  gazebo_attached_.store(false);
  bool ever_attached = false;
  int tf_warn_count = 0;
  int joint_warn_count = 0;
  geometry_msgs::msg::Pose estimated_object_pose;
  estimated_object_pose.position.x = object_x_;
  estimated_object_pose.position.y = object_y_;
  estimated_object_pose.position.z = object_z_;
  estimated_object_pose.orientation.w = 1.0;
  double offset_x = 0.0;
  double offset_y = 0.0;
  double offset_z = 0.0;

  while (rclcpp::ok() && !gazebo_follow_stop_.load()) {
    double q7_left = 0.02;
    double q7_right = 0.02;
    bool have_joint = false;
    {
      std::lock_guard<std::mutex> lock(joint_state_mutex_);
      q7_left = joint7_left_pos_;
      q7_right = joint7_right_pos_;
      have_joint = have_joint7_left_ && have_joint7_right_;
    }
    if (!have_joint) {
      if (joint_warn_count++ == 0) {
        RCLCPP_WARN(LOGGER, "Waiting for joint_7_left/right feedback before Gazebo object attach");
      }
      std::this_thread::sleep_for(sleep_ms);
      continue;
    }
    geometry_msgs::msg::TransformStamped tf_world_attach;
    try {
      tf_world_attach = tf_buffer_->lookupTransform("world", gazebo_attach_link_, tf2::TimePointZero);
    } catch (const tf2::TransformException& ex) {
      if (tf_warn_count++ == 0) {
        RCLCPP_WARN(LOGGER, "Waiting for TF world -> %s before Gazebo object attach: %s",
                    gazebo_attach_link_.c_str(), ex.what());
      }
      std::this_thread::sleep_for(sleep_ms);
      continue;
    }

    geometry_msgs::msg::Pose attach_pose;
    attach_pose.position.x = tf_world_attach.transform.translation.x;
    attach_pose.position.y = tf_world_attach.transform.translation.y;
    attach_pose.position.z = tf_world_attach.transform.translation.z;
    attach_pose.orientation = tf_world_attach.transform.rotation;

    const double dx = attach_pose.position.x - estimated_object_pose.position.x;
    const double dy = attach_pose.position.y - estimated_object_pose.position.y;
    const double dz = attach_pose.position.z - estimated_object_pose.position.z;
    const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (!attached_physically) {
      const bool close_cmd =
          q7_left <= gazebo_close_threshold_ || q7_right <= gazebo_close_threshold_;
      const bool force_attach = gazebo_force_attach_.load();
      const bool fingers_started_to_close =
          q7_left < (gazebo_open_threshold_ - 1e-4) ||
          q7_right < (gazebo_open_threshold_ - 1e-4);
      const bool near_object =
          (gazebo_attach_distance_threshold_ <= 0.0) ||
          (distance <= gazebo_attach_distance_threshold_);
      if (((close_cmd && fingers_started_to_close) || (force_attach && fingers_started_to_close)) && near_object) {
        // Force strict centering in the gripper: once attach is accepted, the
        // object is pinned exactly at attach_frame (midpoint between fingers).
        offset_x = 0.0;
        offset_y = 0.0;
        offset_z = 0.0;
        attached_physically = true;
        gazebo_attached_.store(true);
        ever_attached = true;
        RCLCPP_INFO(LOGGER,
                    "Gazebo physical attach engaged (q7_left=%.4f, q7_right=%.4f, distance=%.4f, forced=%s)",
                    q7_left, q7_right, distance, force_attach ? "true" : "false");
      } else if (force_attach && !near_object) {
        RCLCPP_WARN_THROTTLE(LOGGER, *node_->get_clock(), 1500,
                             "Gazebo attach requested while gripper is still %.4f m from the object",
                             distance);
      } else if (force_attach && !fingers_started_to_close) {
        RCLCPP_WARN_THROTTLE(LOGGER, *node_->get_clock(), 1500,
                             "Gazebo attach waiting for joint_7 closure feedback (q7_left=%.4f q7_right=%.4f)",
                             q7_left, q7_right);
      }
    }

    if (attached_physically) {
      geometry_msgs::msg::Pose target_pose = attach_pose;
      target_pose.position.x += offset_x;
      target_pose.position.y += offset_y;
      target_pose.position.z += offset_z;

      if (sendGazeboObjectPose(target_pose)) {
        estimated_object_pose = target_pose;
      }

      if (!gazebo_force_attach_.load() &&
          q7_left >= gazebo_open_threshold_ &&
          q7_right >= gazebo_open_threshold_) {
        attached_physically = false;
        gazebo_attached_.store(false);
        RCLCPP_INFO(LOGGER, "Gazebo physical attach released (q7_left=%.4f, q7_right=%.4f)",
                    q7_left, q7_right);
      }
    }

    std::this_thread::sleep_for(sleep_ms);
  }

  if (!ever_attached) {
    RCLCPP_WARN(LOGGER, "Gazebo physical attach never engaged during task execution");
  }
  gazebo_attached_.store(false);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

bool MTCTaskNode::setupPlanningScene()
{
  moveit_msgs::msg::CollisionObject object;
  object.id = "object";
  object.header.frame_id = world_frame_;
  object.operation = moveit_msgs::msg::CollisionObject::ADD;
  object.primitives.resize(1);
  if (object_shape_ == "cylinder") {
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    object.primitives[0].dimensions.resize(2);
    object.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] = object_height_;
    object.primitives[0].dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] = object_radius_;
  } else {
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    object.primitives[0].dimensions = { object_size_, object_size_, object_size_ };
  }

  geometry_msgs::msg::Pose pose;
  pose.position.x = object_x_;
  pose.position.y = object_y_;
  pose.position.z = object_z_;
  pose.orientation.w = 1.0;
  object.pose = pose;
  geometry_msgs::msg::Pose primitive_pose;
  primitive_pose.orientation.w = 1.0;
  object.primitive_poses.push_back(primitive_pose);

  moveit::planning_interface::PlanningSceneInterface psi;
  const auto known_objects = psi.getKnownObjectNames();
  if (!known_objects.empty()) {
    psi.removeCollisionObjects(known_objects);
    rclcpp::sleep_for(std::chrono::milliseconds(200));
  }

  for (int attempt = 1; attempt <= 12; ++attempt)
  {
    const bool apply_ok = psi.applyCollisionObject(object);
    if (!apply_ok) {
      RCLCPP_WARN(LOGGER, "applyCollisionObject() failed on attempt %d", attempt);
      psi.addCollisionObjects({ object });
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline)
    {
      const auto objects = psi.getObjects({ object.id });
      if (objects.find(object.id) != objects.end())
      {
        double rx = object_x_;
        double ry = object_y_;
        double rz = object_z_;
        const auto& obj = objects.at(object.id);
        if (obj.pose.orientation.w != 0.0 || obj.pose.position.x != 0.0 || obj.pose.position.y != 0.0 ||
            obj.pose.position.z != 0.0) {
          rx = obj.pose.position.x;
          ry = obj.pose.position.y;
          rz = obj.pose.position.z;
        }
        if (!obj.primitive_poses.empty()) {
          rx += obj.primitive_poses.front().position.x;
          ry += obj.primitive_poses.front().position.y;
          rz += obj.primitive_poses.front().position.z;
        }

        if (object_shape_ == "cylinder") {
          RCLCPP_INFO(LOGGER,
                      "Scene object ready: id=%s shape=cylinder h=%.3f r=%.3f frame=%s pos=(%.3f, %.3f, %.3f)",
                      object.id.c_str(),
                      object_height_,
                      object_radius_,
                      world_frame_.c_str(),
                      rx,
                      ry,
                      rz);
        } else {
          RCLCPP_INFO(LOGGER,
                      "Scene object ready: id=%s shape=cube size=%.3f frame=%s pos=(%.3f, %.3f, %.3f)",
                      object.id.c_str(),
                      object_size_,
                      world_frame_.c_str(),
                      rx,
                      ry,
                      rz);
        }
        return true;
      }
      rclcpp::sleep_for(std::chrono::milliseconds(120));
    }

    RCLCPP_WARN(LOGGER,
                "Object '%s' not visible in planning scene yet (attempt %d/12), retrying...",
                object.id.c_str(),
                attempt);
  }

  RCLCPP_ERROR(LOGGER, "Failed to publish object '%s' in planning scene", object.id.c_str());
  return false;
}

void MTCTaskNode::doTask()
{
  if (execution_mode_ == "direct") {
    startGazeboObjectFollower();
    runDirectPickPlaceDemo();
    stopGazeboObjectFollower();
    return;
  }

  RCLCPP_INFO(LOGGER, "Auto pick-and-place start...");
  try {
    task_ = createTask();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(LOGGER, "Creation tache impossible: %s", e.what());
    return;
  }

  try
  {
    task_.init();
  }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }

  const size_t requested_solutions = 3;
  RCLCPP_INFO(LOGGER, "MTC planning started (requested_solutions=%zu)...", requested_solutions);
  auto plan_future = std::async(std::launch::async, [this, requested_solutions]() {
    return task_.plan(requested_solutions);
  });
  constexpr auto kPlanTimeout = std::chrono::seconds(12);
  if (plan_future.wait_for(kPlanTimeout) != std::future_status::ready) {
    RCLCPP_ERROR(LOGGER, "Task planning timeout after %ld s", kPlanTimeout.count());
    RCLCPP_WARN(LOGGER, "Falling back to direct mode so the robot still executes pick-place.");
    startGazeboObjectFollower();
    runDirectPickPlaceDemo();
    stopGazeboObjectFollower();
    return;
  }

  if (!plan_future.get())
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    RCLCPP_WARN(LOGGER, "Falling back to direct mode so the robot still executes pick-place.");
    startGazeboObjectFollower();
    runDirectPickPlaceDemo();
    stopGazeboObjectFollower();
    return;
  }

  const auto& planned_solutions = task_.solutions();
  if (planned_solutions.empty()) {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning returned no executable solution");
    RCLCPP_WARN(LOGGER, "Falling back to direct mode so the robot still executes pick-place.");
    startGazeboObjectFollower();
    runDirectPickPlaceDemo();
    stopGazeboObjectFollower();
    return;
  }
  std::vector<std::shared_ptr<const moveit::task_constructor::SolutionBase>> solution_vec;
  solution_vec.reserve(planned_solutions.size());
  for (const auto& s : planned_solutions) {
    solution_vec.push_back(s);
  }

  size_t best_index = 0;
  double best_cost = std::numeric_limits<double>::infinity();
  const size_t eval_count = std::min<size_t>(solution_vec.size(), 3);
  for (size_t i = 0; i < eval_count; ++i) {
    const double c = solution_vec[i]->cost();
    RCLCPP_INFO(LOGGER, "MTC solution %zu/%zu cost=%.6f", i + 1, eval_count, c);
    if (c < best_cost) {
      best_cost = c;
      best_index = i;
    }
  }
  RCLCPP_INFO(LOGGER,
              "Task planning succeeded with %zu solution(s); selecting best among first %zu -> #%zu (cost=%.6f)",
              solution_vec.size(), eval_count, best_index + 1, best_cost);
  task_.introspection().publishSolution(*solution_vec[best_index]);

  startGazeboObjectFollower();
  auto result = task_.execute(*solution_vec[best_index]);
  stopGazeboObjectFollower();
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }

  return;
}

mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("demo task");
  task.loadRobotModel(node_);
  if (!refreshTcpFromModel(task.getRobotModel())) {
    throw std::runtime_error("TCP: FK depuis robot_description impossible.");
  }

  // Set task properties
  task.setProperty("group", arm_group_name_);
  task.setProperty("eef", hand_group_name_);
  {
    geometry_msgs::msg::PoseStamped ik_msg;
    ik_msg.header.frame_id = tcpParentLinkForIk();
    mtc_tutorial::isometryToPoseMsg(tcpInParentIsometryForIk(), ik_msg.pose);
    task.setProperty("ik_frame", ik_msg);
  }

  mtc::Stage* current_state_ptr = nullptr;  // Forward current_state on to grasp pose generator
  auto stage_state_current = std::make_unique<mtc::stages::CurrentState>("current");
  current_state_ptr = stage_state_current.get();
  task.add(std::move(stage_state_current));

  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  sampling_planner->setPlannerId("RRTConnectkConfigDefault");
  sampling_planner->setTimeout(5.0);
  sampling_planner->setProperty("max_velocity_scaling_factor", 0.2);
  sampling_planner->setProperty("max_acceleration_scaling_factor", 0.2);

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  interpolation_planner->setProperty("max_velocity_scaling_factor", 0.2);
  interpolation_planner->setProperty("max_acceleration_scaling_factor", 0.2);

  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(0.2);
  cartesian_planner->setMaxAccelerationScalingFactor(0.2);
  cartesian_planner->setStepSize(cartesian_step_size_);
  cartesian_planner->setJumpThreshold(jump_threshold_);

  // clang-format off
  auto stage_open_hand =
      std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
  // clang-format on
  stage_open_hand->setGroup(hand_group_name_);
  stage_open_hand->setGoal(hand_open_pose_);
  task.add(std::move(stage_open_hand));

  {
    auto stage_pregrasp_front =
        std::make_unique<mtc::stages::MoveTo>("pregrasp front", interpolation_planner);
    stage_pregrasp_front->setGroup(arm_group_name_);
    stage_pregrasp_front->setGoal("pregrasp_front");
    task.add(std::move(stage_pregrasp_front));
  }

  // Bias shoulder yaw toward target so the arm approaches from the forward side
  // instead of selecting a mirrored / backward configuration.
  {
    const double desired_yaw = std::clamp(std::atan2(object_y_, object_x_), -1.57079633, 1.57079633);
    auto stage_face_object = std::make_unique<mtc::stages::MoveTo>("face object", interpolation_planner);
    stage_face_object->setGroup(arm_group_name_);
    stage_face_object->setGoal(std::map<std::string, double>{ { "joint_1", desired_yaw } });
    task.add(std::move(stage_face_object));
  }

  // clang-format off
  auto stage_move_to_pick = std::make_unique<mtc::stages::Connect>(
      "move to pick",
      mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner } });
  // clang-format on
  stage_move_to_pick->setTimeout(5.0);
  stage_move_to_pick->properties().configureInitFrom(mtc::Stage::PARENT);
  task.add(std::move(stage_move_to_pick));

  // clang-format off
  mtc::Stage* attach_object_stage =
      nullptr;  // Forward attach_object_stage to place pose generator
  // clang-format on

  // This is an example of SerialContainer usage. It's not strictly needed here.
  // In fact, `task` itself is a SerialContainer by default.
  {
    auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
    task.properties().exposeTo(grasp->properties(), { "eef", "group", "ik_frame" });
    // clang-format off
    grasp->properties().configureInitFrom(mtc::Stage::PARENT,
                                          { "eef", "group", "ik_frame" });
    // clang-format on

    {
      // clang-format off
      auto stage =
          std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
      // clang-format on
      stage->properties().set("marker_ns", "approach_object");
      stage->properties().set("link", hand_frame_);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(approach_min_, approach_max_);

      // Approach from above in world frame (more robust for table pick)
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = world_frame_;
      vec.vector.z = -1.0;
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }

    {
      auto stage =
          std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision for grasp IK");
      // In backward propagation this stage would invert ACM edits and re-check
      // collisions, which rejects grasp candidates already touching the object.
      // Be permissive during grasp IK back-propagation: generated grasp states can
      // already be in contact with grasp_frame/attach_frame and fail otherwise.
      const auto all_robot_links = task.getRobotModel()->getLinkModelNames();
      stage->allowCollisions("object", all_robot_links, true);
      stage->allowCollisions("object", true);
      grasp->insert(std::move(stage));
    }

    /****************************************************
  ---- *               Generate Grasp Pose                *
     ***************************************************/
    {
      // Sample grasp pose
      auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      stage->properties().set("marker_ns", "grasp_pose");
      stage->setPreGraspPose(hand_open_pose_);
      stage->setObject("object");
      // Faster sampling: reduces planning time significantly.
      stage->setAngleDelta(M_PI / 8);
      stage->setRotationAxis(Eigen::Vector3d::UnitZ());
      stage->setMonitoredStage(current_state_ptr);  // Hook into current state

      // Keep grasp orientation permissive and only bias the vertical grasp offset.
      // Forward-facing bias is handled by the explicit "face object" stage.
      const Eigen::Isometry3d tcp_in_gripper = tcpInParentIsometryForIk();
      Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();
      grasp_frame_transform.translation().x() = grasp_offset_x_;
      grasp_frame_transform.translation().y() = grasp_offset_y_;
      grasp_frame_transform.translation().z() = grasp_offset_z_;

      // Compute IK
      // clang-format off
      auto wrapper =
          std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
      // clang-format on
      wrapper->setMaxIKSolutions(48);
      wrapper->setMinSolutionDistance(0.03);
      wrapper->setIgnoreCollisions(true);
      wrapper->setIKFrame(tcp_in_gripper * grasp_frame_transform, tcpParentLinkForIk());
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      grasp->insert(std::move(wrapper));
    }

    {
      // clang-format off
      auto stage =
          std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (hand,object)");
      stage->allowCollisions("object",
                             task.getRobotModel()
                                 ->getJointModelGroup(hand_group_name_)
                                 ->getLinkModelNamesWithCollisionGeometry(),
                             true);
      // clang-format on
      stage->allowCollisions("object", true);
      grasp->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
      stage->setGroup(hand_group_name_);
      stage->setGoal(hand_close_pose_);
      grasp->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
      stage->attachObject("object", hand_frame_);
      attach_object_stage = stage.get();
      grasp->insert(std::move(stage));
    }

    {
      // clang-format off
      auto stage =
          std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
      // clang-format on
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(lift_min_, lift_max_);
      stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
      stage->properties().set("marker_ns", "lift_object");

      // Set upward direction
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = world_frame_;
      vec.vector.z = 1.0;
      stage->setDirection(vec);
      grasp->insert(std::move(stage));
    }
    task.add(std::move(grasp));
  }

  {
    // clang-format off
    auto stage_move_to_place = std::make_unique<mtc::stages::Connect>(
        "move to place",
        mtc::stages::Connect::GroupPlannerVector{ { arm_group_name_, sampling_planner },
                                                  { hand_group_name_, interpolation_planner } });
    // clang-format on
    stage_move_to_place->setTimeout(5.0);
    stage_move_to_place->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage_move_to_place));
  }

  {
    auto place = std::make_unique<mtc::SerialContainer>("place object");
    task.properties().exposeTo(place->properties(), { "eef", "group", "ik_frame" });
    // clang-format off
    place->properties().configureInitFrom(mtc::Stage::PARENT,
                                          { "eef", "group", "ik_frame" });
    // clang-format on

    /****************************************************
  ---- *               Generate Place Pose                *
     ***************************************************/
    {
      // Sample place pose
      auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      stage->properties().set("marker_ns", "place_pose");
      stage->setObject("object");

      geometry_msgs::msg::PoseStamped target_pose_msg;
      target_pose_msg.header.frame_id = world_frame_;
      target_pose_msg.pose.position.x = place_x_;
      target_pose_msg.pose.position.y = place_y_;
      target_pose_msg.pose.position.z = place_z_;
      target_pose_msg.pose.orientation.w = 1.0;
      stage->setPose(target_pose_msg);
      stage->setMonitoredStage(attach_object_stage);  // Hook into attach_object_stage

      // Compute IK
      // clang-format off
      auto wrapper =
          std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
      // clang-format on
      wrapper->setMaxIKSolutions(24);
      wrapper->setMinSolutionDistance(0.03);
      wrapper->setIKFrame("object");
      wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      place->insert(std::move(wrapper));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
      stage->setGroup(hand_group_name_);
      stage->setGoal(hand_open_pose_);
      place->insert(std::move(stage));
    }

    {
      // clang-format off
      auto stage =
          std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
      stage->allowCollisions("object",
                             task.getRobotModel()
                                 ->getJointModelGroup(hand_group_name_)
                                 ->getLinkModelNamesWithCollisionGeometry(),
                             false);
      // clang-format on
      stage->allowCollisions("object", false);
      place->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
      stage->detachObject("object", hand_frame_);
      place->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(retreat_min_, retreat_max_);
      stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
      stage->properties().set("marker_ns", "retreat");

      // Set retreat direction
      geometry_msgs::msg::Vector3Stamped vec;
      vec.header.frame_id = world_frame_;
      vec.vector.x = -0.3;
      vec.vector.z = 0.2;
      stage->setDirection(vec);
      place->insert(std::move(stage));
    }
    task.add(std::move(place));
  }

  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("return home", interpolation_planner);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage->setGoal(arm_home_pose_);
    task.add(std::move(stage));
  }
  return task;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  if (mtc_task_node->setupPlanningScene())
  {
    mtc_task_node->doTask();
  }
  else
  {
    RCLCPP_ERROR(LOGGER, "Skip task execution because planning scene object is missing");
  }

  rclcpp::shutdown();
  spin_thread->join();
  return 0;
}
