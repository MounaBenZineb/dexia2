#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <shape_msgs/msg/solid_primitive.hpp>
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
#include <Eigen/Geometry>
#include "mtc_tutorial/tcp_ik_frame.hpp"

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

  void doTask();

  bool setupPlanningScene();

private:
  // Compose an MTC task from a series of stages.
  mtc::Task createTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;

  std::string world_frame_;
  std::string arm_group_name_;
  std::string hand_group_name_;
  std::string hand_frame_;
  std::string arm_home_pose_;
  std::string hand_open_pose_;
  std::string hand_close_pose_;

  double object_x_;
  double object_y_;
  double object_z_;
  double place_x_;
  double place_y_;
  double place_z_;
  double object_size_;
  double grasp_offset_z_;
  double approach_min_;
  double approach_max_;
  double lift_min_;
  double lift_max_;
  double retreat_min_;
  double retreat_max_;
  int max_solutions_;

  bool refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model);
  Eigen::Isometry3d tcpInParentIsometryForIk();
  std::string tcpParentLinkForIk() const;

  std::string tcp_tool_frame_;
  bool tcp_tool_frame_required_{ false };
  bool tcp_warn_nonfixed_{ true };
  std::string tcp_parent_link_;
  Eigen::Isometry3d tcp_parent_T_tcp_{ Eigen::Isometry3d::Identity() };
  bool tcp_cache_ready_{ false };
  bool tcp_logged_once_{ false };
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

  object_x_ = get_double("object_x", 0.30);
  object_y_ = get_double("object_y", 0.12);
  object_z_ = get_double("object_z", 0.0525);
  place_x_ = get_double("place_x", 0.30);
  place_y_ = get_double("place_y", -0.15);
  place_z_ = get_double("place_z", 0.0525);

  object_size_ = get_double("object_size", 0.015);
  grasp_offset_z_ = get_double("grasp_offset_z", 0.08);
  approach_min_ = get_double("approach_min", 0.04);
  approach_max_ = get_double("approach_max", 0.12);
  lift_min_ = get_double("lift_min", 0.04);
  lift_max_ = get_double("lift_max", 0.12);
  retreat_min_ = get_double("retreat_min", 0.04);
  retreat_max_ = get_double("retreat_max", 0.12);
  max_solutions_ = get_int("max_solutions", 5);

  tcp_tool_frame_ = get_string("tcp_tool_frame", "");
  tcp_tool_frame_required_ = get_bool("tcp_tool_frame_required", false);
  tcp_warn_nonfixed_ = get_bool("tcp_warn_if_joint_not_fixed", true);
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
  object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
  object.primitives[0].dimensions = { object_size_, object_size_, object_size_ };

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

        RCLCPP_INFO(LOGGER,
                    "Scene object ready: id=%s shape=cube size=%.3f frame=%s pos=(%.3f, %.3f, %.3f)",
                    object.id.c_str(),
                    object_size_,
                    world_frame_.c_str(),
                    rx,
                    ry,
                    rz);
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

  if (!task_.plan(max_solutions_))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }
  task_.introspection().publishSolution(*task_.solutions().front());

  auto result = task_.execute(*task_.solutions().front());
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
  sampling_planner->setProperty("max_velocity_scaling_factor", 0.2);
  sampling_planner->setProperty("max_acceleration_scaling_factor", 0.2);

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  interpolation_planner->setProperty("max_velocity_scaling_factor", 0.2);
  interpolation_planner->setProperty("max_acceleration_scaling_factor", 0.2);

  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(0.2);
  cartesian_planner->setMaxAccelerationScalingFactor(0.2);
  cartesian_planner->setStepSize(.01);

  // clang-format off
  auto stage_open_hand =
      std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
  // clang-format on
  stage_open_hand->setGroup(hand_group_name_);
  stage_open_hand->setGoal(hand_open_pose_);
  task.add(std::move(stage_open_hand));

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
      auto links =
          task.getRobotModel()->getJointModelGroup(hand_group_name_)->getLinkModelNamesWithCollisionGeometry();
      links.push_back(hand_frame_);
      stage->allowCollisions("object", links, true);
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
      stage->setAngleDelta(M_PI / 12);
      stage->setMonitoredStage(current_state_ptr);  // Hook into current state

      // T_parent_tcp (URDF) puis orientation / offset heuristique dans le repère TCP.
      const Eigen::Isometry3d tcp_in_gripper = tcpInParentIsometryForIk();
      Eigen::Isometry3d grasp_frame_transform;
      Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
      grasp_frame_transform.linear() = q.matrix();
      grasp_frame_transform.translation().z() = grasp_offset_z_;

      // Compute IK
      // clang-format off
      auto wrapper =
          std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
      // clang-format on
      wrapper->setMaxIKSolutions(24);
      wrapper->setMinSolutionDistance(0.05);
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
      wrapper->setMaxIKSolutions(2);
      wrapper->setMinSolutionDistance(1.0);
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
