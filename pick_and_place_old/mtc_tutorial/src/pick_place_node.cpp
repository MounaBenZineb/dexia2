#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <queue>
#include <set>
#include <array>
#include <vector>
#include <stdexcept>

#include <boost/variant/get.hpp>
#include <Eigen/Geometry>
#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/object_color.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/apply_planning_scene.hpp>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_msgs/srv/get_planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "mtc_tutorial/mtc_ik_reinit.hpp"
#include "mtc_tutorial/tcp_ik_frame.hpp"

namespace mtc = moveit::task_constructor;

namespace {

constexpr double kTableH = 0.20;
constexpr double kTopThick = 0.015;
/// Hauteur du plateau du mesh ``wood_table.stl`` (repère base_link, mesh posé à z=0).
/// Les primitives ``appendWoodTable`` utilisent ``kTableH + kTopThick`` ; le STL est plus bas.
constexpr double kWoodMeshTableSurfaceZ = 0.1275;
constexpr double kLegSize = 0.018;
constexpr double kTableW = 0.40;
constexpr double kTableTopW = kTableW;  // un peu plus grand pour un rendu plus realiste
constexpr double kLegInset = 0.012;
constexpr double kApronThickness = 0.012;
constexpr double kApronHeight = 0.022;
constexpr const char* kWoodTableMeshResource = "package://mtc_tutorial/meshes/wood_table.stl";
constexpr float kWoodTopR = 0.56f;
constexpr float kWoodTopG = 0.36f;
constexpr float kWoodTopB = 0.20f;
constexpr float kWoodLegR = 0.45f;
constexpr float kWoodLegG = 0.29f;
constexpr float kWoodLegB = 0.16f;
constexpr double kCubeSize = 0.025;

/** Pose outil « dessus du cube » (Rx+90°), même logique que le fallback force_arm_motion. */
static geometry_msgs::msg::PoseStamped makeTopDownGraspPose(const std::string& base_frame, double object_x,
                                                             double object_y, double object_z,
                                                             bool use_planning_scene_tables, double goal_bias_x,
                                                             double goal_bias_y, double goal_bias_z) {
  geometry_msgs::msg::PoseStamped target_pose;
  target_pose.header.frame_id = base_frame;
  Eigen::Matrix3d R;
  R << 1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0;
  Eigen::Quaterniond q(R);
  target_pose.pose.orientation.w = q.w();
  target_pose.pose.orientation.x = q.x();
  target_pose.pose.orientation.y = q.y();
  target_pose.pose.orientation.z = q.z();
  const double grasp_z_offset = use_planning_scene_tables ? 0.02 : (kCubeSize / 2.0);
  // Biais base_link : primitive au centre cube vs TCP entre les doigts (repère gripper_left / URDF).
  target_pose.pose.position.x = object_x + goal_bias_x;
  target_pose.pose.position.y = object_y + goal_bias_y;
  target_pose.pose.position.z = object_z + grasp_z_offset + goal_bias_z;
  return target_pose;
}

static std::string trimString(const std::string& s) {
  size_t a = 0;
  while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) {
    ++a;
  }
  size_t b = s.size();
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
    --b;
  }
  return s.substr(a, b - a);
}

enum class PickableShape { BOX, CYLINDER, SPHERE, CONE_BOX, TALL_BOX };

struct PickableSlot {
  const char* id;
  // Pick offset from (pick_table_x, pick_table_y)
  double dx;
  double dy;
  // Place offset from (place_table_x, place_table_y) — unique per object
  double place_dx;
  double place_dy;
  PickableShape shape;
  float cr;
  float cg;
  float cb;
  double dim1; // box w / cylinder radius / sphere radius
  double dim2; // box d / cylinder height
  double dim3; // box h / unused
};

// ─────────────────────────────────────────────────────────────────────────────
// 5 canonical objects: cube (red), cylinder (green), sphere (blue),
//                      tall-box (yellow), cone-placeholder (magenta).
// Each has a unique pick offset AND a unique place offset on the place table.
// ─────────────────────────────────────────────────────────────────────────────
static constexpr PickableSlot kPickableCatalog[] = {
  // id                  pick_dx pick_dy  place_dx place_dy  shape              R     G     B    dim1   dim2   dim3
  {"cube_red_1",          0.00,   0.00,    0.00,    0.00,  PickableShape::BOX,       1.0f, 0.1f, 0.1f, 0.025, 0.025, 0.025},
  {"cylinder_green_2",    0.08,   0.00,    0.08,    0.00,  PickableShape::CYLINDER,  0.1f, 0.8f, 0.2f, 0.012, 0.045, 0.0},
  {"sphere_blue_3",      -0.08,   0.00,   -0.08,    0.00,  PickableShape::SPHERE,    0.1f, 0.3f, 1.0f, 0.015, 0.0,   0.0},
  {"box_yellow_4",        0.00,   0.08,    0.00,    0.08,  PickableShape::TALL_BOX,  1.0f, 0.9f, 0.1f, 0.020, 0.020, 0.040},
  {"cone_magenta_5",      0.00,  -0.08,    0.00,   -0.08,  PickableShape::CONE_BOX,  0.9f, 0.0f, 0.9f, 0.022, 0.040, 0.0},
};

static const PickableSlot* findPickableSlot(const std::string& id) {
  for (const auto& s : kPickableCatalog) {
    if (id == s.id) {
      return &s;
    }
  }
  return nullptr;
}

static bool isValidPickObjectId(const std::string& id) {
  // Matches IDs of the form: <shape>_<color>_<number>
  // shape  : cube | cylinder | sphere | box | cone
  // color  : red | blue | green | yellow | magenta | orange | white
  static const std::regex re(
      "^(cube|cylinder|sphere|box|cone|circle|triangle|rectangle)_"
      "(red|blue|green|yellow|magenta|orange|white|cyan)_[0-9]+$",
      std::regex::ECMAScript);
  return std::regex_match(id, re);
}

static void pushObjectColor(moveit_msgs::msg::PlanningScene& scene, const std::string& id, float r, float g,
                            float b) {
  moveit_msgs::msg::ObjectColor oc;
  oc.id = id;
  oc.color.r = r;
  oc.color.g = g;
  oc.color.b = b;
  oc.color.a = 1.0f;
  scene.object_colors.push_back(oc);
}

void appendBox(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
               double w, double d, double h, double x, double y, double z) {
  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::BOX;
  prim.dimensions = {static_cast<float>(w), static_cast<float>(d), static_cast<float>(h)};
  obj.primitives.push_back(prim);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  obj.primitive_poses.push_back(pose);
  scene.world.collision_objects.push_back(obj);
}

void appendColoredBox(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
                      double w, double d, double h, double x, double y, double z, float cr, float cg, float cb) {
  appendBox(scene, frame_id, id, w, d, h, x, y, z);
  pushObjectColor(scene, id, cr, cg, cb);
}

bool appendColoredMesh(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
                       const std::string& resource, const geometry_msgs::msg::Pose& pose, float cr, float cg,
                       float cb) {
  std::unique_ptr<shapes::Mesh> mesh(shapes::createMeshFromResource(resource));
  if (!mesh) {
    return false;
  }

  shapes::ShapeMsg shape_msg;
  if (!shapes::constructMsgFromShape(mesh.get(), shape_msg)) {
    return false;
  }
  const auto* mesh_msg = boost::get<shape_msgs::msg::Mesh>(&shape_msg);
  if (mesh_msg == nullptr) {
    return false;
  }

  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  obj.meshes.push_back(*mesh_msg);
  obj.mesh_poses.push_back(pose);
  scene.world.collision_objects.push_back(obj);
  pushObjectColor(scene, id, cr, cg, cb);
  return true;
}

bool appendWoodTableMesh(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
                         double cx, double cy) {
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = cx;
  pose.position.y = cy;
  pose.position.z = 0.0;
  return appendColoredMesh(scene, frame_id, id, kWoodTableMeshResource, pose, kWoodTopR, kWoodTopG, kWoodTopB);
}

void appendWoodTable(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& prefix,
                     double cx, double cy) {
  appendColoredBox(scene, frame_id, prefix + "_top", kTableTopW, kTableTopW, kTopThick, cx, cy,
                   kTableH + kTopThick / 2.0, kWoodTopR, kWoodTopG, kWoodTopB);

  const double leg_off = kTableTopW / 2.0 - kLegSize / 2.0 - kLegInset;
  int leg_i = 0;
  for (const int sx : {-1, 1}) {
    for (const int sy : {-1, 1}) {
      appendColoredBox(scene, frame_id, prefix + "_leg_" + std::to_string(leg_i++), kLegSize, kLegSize, kTableH,
                       cx + sx * leg_off, cy + sy * leg_off, kTableH / 2.0, kWoodLegR, kWoodLegG, kWoodLegB);
    }
  }

  // Traverses sous le plateau pour un rendu de table plus "réel".
  const double apron_z = kTableH - kApronHeight / 2.0;
  const double apron_span = 2.0 * (leg_off - kLegSize / 2.0);
  const double apron_pos = leg_off - kLegSize / 2.0 + kApronThickness / 2.0;
  appendColoredBox(scene, frame_id, prefix + "_apron_front", apron_span, kApronThickness, kApronHeight, cx,
                   cy + apron_pos, apron_z, kWoodLegR, kWoodLegG, kWoodLegB);
  appendColoredBox(scene, frame_id, prefix + "_apron_back", apron_span, kApronThickness, kApronHeight, cx,
                   cy - apron_pos, apron_z, kWoodLegR, kWoodLegG, kWoodLegB);
  appendColoredBox(scene, frame_id, prefix + "_apron_left", kApronThickness, apron_span, kApronHeight,
                   cx - apron_pos, cy, apron_z, kWoodLegR, kWoodLegG, kWoodLegB);
  appendColoredBox(scene, frame_id, prefix + "_apron_right", kApronThickness, apron_span, kApronHeight,
                   cx + apron_pos, cy, apron_z, kWoodLegR, kWoodLegG, kWoodLegB);
}

void appendCylinder(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
                    double radius, double height, double x, double y, double z, float cr, float cg, float cb) {
  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  prim.dimensions = {static_cast<float>(height), static_cast<float>(radius)};
  obj.primitives.push_back(prim);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  obj.primitive_poses.push_back(pose);
  scene.world.collision_objects.push_back(obj);
  pushObjectColor(scene, id, cr, cg, cb);
}

void appendSphere(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id, const std::string& id,
                  double radius, double x, double y, double z, float cr, float cg, float cb) {
  moveit_msgs::msg::CollisionObject obj;
  obj.id = id;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = shape_msgs::msg::SolidPrimitive::SPHERE;
  prim.dimensions = {static_cast<float>(radius)};
  obj.primitives.push_back(prim);
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  obj.primitive_poses.push_back(pose);
  scene.world.collision_objects.push_back(obj);
  pushObjectColor(scene, id, cr, cg, cb);
}

/// Cone approximated as a slim box (MoveIt SolidPrimitive has no CONE type).
void appendConePlaceholder(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id,
                           const std::string& id, double base_radius, double height,
                           double x, double y, double z, float cr, float cg, float cb) {
  // Use a cylinder as the best collision primitive approximation for a cone.
  appendCylinder(scene, frame_id, id, base_radius * 0.6, height, x, y, z, cr, cg, cb);
}

void appendTrianglePlaceholderBox(moveit_msgs::msg::PlanningScene& scene, const std::string& frame_id,
                                    const std::string& id, double x, double y, double z, float cr, float cg, float cb) {
  // Prisme « triangle » simplifié : boîte fine (visualisation + collision cohérente).
  constexpr double w = 0.028;
  constexpr double d = 0.008;
  constexpr double h = 0.025;
  appendBox(scene, frame_id, id, w, d, h, x, y, z);
  pushObjectColor(scene, id, cr, cg, cb);
}

}  // namespace

class PickPlaceNode : public rclcpp::Node {
public:
  explicit PickPlaceNode(const rclcpp::NodeOptions& options)
      : rclcpp::Node("pick_place_node", options) {
    get_parameter_or("arm_group", arm_group_, std::string("arm"));
    get_parameter_or("gripper_group", gripper_group_, std::string("gripper"));
    get_parameter_or("finger_right_group", finger_right_group_, std::string("finger_right"));
    get_parameter_or("arm_home_pose", arm_home_pose_, std::string("home"));
    get_parameter_or("gripper_open_pose", gripper_open_pose_, std::string("open"));
    get_parameter_or("gripper_close_pose", gripper_close_pose_, std::string("close"));
    // Cibles articulaires pour ouvrir/fermer sans groupe SRDF « gripper » séparé (évite chevauchement
    // joint_7_left avec la chaîne arm → grasp_frame dans MTC Connect).
    get_parameter_or("gripper_open_joint_value", gripper_open_joint_value_, 0.02);
    get_parameter_or("gripper_close_joint_value", gripper_close_joint_value_, 0.006);
    get_parameter_or("base_frame", base_frame_, std::string("base_link"));
    get_parameter_or("eef_link", eef_link_, std::string("grasp_frame"));
    get_parameter_or("attach_link", attach_link_, std::string("attach_frame"));
    get_parameter_or("target_object_id", target_object_id_, std::string("box_blue_1"));
    get_parameter_or("use_colored_shape_slots", use_colored_shape_slots_, true);
    get_parameter_or("spawn_all_slots", spawn_all_slots_, true);
    get_parameter_or("use_planning_scene_tables", use_planning_scene_tables_, false);
    // Tables plus proches du robot = poses pick/place plus souvent dans le volume atteignable.
    get_parameter_or("pick_table_x", pick_table_x_, 0.28);
    get_parameter_or("pick_table_y", pick_table_y_, 0.20);
    get_parameter_or("place_table_x", place_table_x_, 0.28);
    get_parameter_or("place_table_y", place_table_y_, -0.20);
    // Centre de l'unique objet à saisir (repère base_frame), par défaut aligné sur la zone « pick ».
    get_parameter_or("object_x", object_x_, pick_table_x_);
    get_parameter_or("object_y", object_y_, pick_table_y_);
    get_parameter_or("place_x", place_x_, place_table_x_);
    get_parameter_or("place_y", place_y_, place_table_y_);
    // Table mesh : plateau à kWoodMeshTableSurfaceZ ; cubes centrés au-dessus (pas kTableH+kTopThick).
    const double default_z_tables_mesh = kWoodMeshTableSurfaceZ + kCubeSize / 2.0;
    const double default_z_no_tables = kCubeSize / 2.0 + 0.04;
    const double default_cube_z =
        use_planning_scene_tables_ ? default_z_tables_mesh : default_z_no_tables;
    get_parameter_or("object_z", object_z_, default_cube_z);
    get_parameter_or("place_z", place_z_, default_cube_z);

    get_parameter_or("apply_planning_scene_service", apply_scene_service_,
                     std::string("apply_planning_scene"));
    get_parameter_or("get_planning_scene_service", get_scene_service_, std::string("get_planning_scene"));
    get_parameter_or("move_group_ready_timeout_sec", move_group_ready_timeout_sec_, 120.0);
    get_parameter_or("use_rviz_target_pose", use_rviz_target_pose_, true);
    get_parameter_or("force_motion_on_failure", force_motion_on_failure_, false);
    get_parameter_or("place_height_offset", place_height_offset_, 0.015);
    rclcpp::Parameter wait_for_target_param;
    if (get_parameter("wait_for_rviz_target_sec", wait_for_target_param)) {
      if (wait_for_target_param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        wait_for_rviz_target_sec_ = wait_for_target_param.as_double();
      } else if (wait_for_target_param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        wait_for_rviz_target_sec_ = static_cast<double>(wait_for_target_param.as_int());
      } else {
        RCLCPP_WARN(get_logger(),
                    "wait_for_rviz_target_sec type non supporte, utilisation de la valeur par defaut 0.0");
        wait_for_rviz_target_sec_ = 0.0;
      }
    } else {
      wait_for_rviz_target_sec_ = 0.0;
    }

    if (attach_link_ == eef_link_) {
      RCLCPP_INFO(get_logger(),
                  "attach_link identique a eef_link (%s): configuration stable pour IK place.", eef_link_.c_str());
    }

    // Parametres pick & place (utilises dans la pipeline MTC)
    get_parameter_or("approach_distance", approach_distance_, 0.10);
    get_parameter_or("lift_distance", lift_distance_, 0.10);
    get_parameter_or("velocity_scaling", velocity_scaling_, 0.5);
    get_parameter_or("planning_time", planning_time_, 10.0);
    get_parameter_or("enable_approach_stage", enable_approach_stage_, false);
    get_parameter_or("grasp_center_z_offset", grasp_center_z_offset_, 0.0);
    get_parameter_or("grasp_center_y_offset", grasp_center_y_offset_, 0.0);
    get_parameter_or("grasp_goal_bias_x", grasp_goal_bias_x_, 0.0);
    get_parameter_or("grasp_goal_bias_y", grasp_goal_bias_y_, 0.0);
    get_parameter_or("grasp_goal_bias_z", grasp_goal_bias_z_, 0.0);
    // Optionnel : si non vide, doit correspondre au parent URDF du lien TCP (sinon WARN une fois).
    get_parameter_or("grasp_ik_parent_link", grasp_ik_parent_link_, std::string(""));
    get_parameter_or("grasp_ik_tool_tune_roll", grasp_ik_tool_tune_rpy_[0], 0.0);
    get_parameter_or("grasp_ik_tool_tune_pitch", grasp_ik_tool_tune_rpy_[1], 0.0);
    get_parameter_or("grasp_ik_tool_tune_yaw", grasp_ik_tool_tune_rpy_[2], 0.0);
    get_parameter_or("tcp_tool_frame", tcp_tool_frame_, std::string(""));
    get_parameter_or("tcp_tool_frame_required", tcp_tool_frame_required_, false);
    get_parameter_or("tcp_warn_if_joint_not_fixed", tcp_warn_if_joint_not_fixed_, true);

    apply_scene_client_ = create_client<moveit_msgs::srv::ApplyPlanningScene>(apply_scene_service_);
    get_scene_client_ = create_client<moveit_msgs::srv::GetPlanningScene>(get_scene_service_);

    rclcpp::QoS trigger_qos(10);
    trigger_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    trigger_sub_ = create_subscription<std_msgs::msg::String>(
        "/trigger_pick_place", trigger_qos,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          const std::string t = trimString(msg->data);
          {
            std::lock_guard<std::mutex> lk(pick_scene_mutex_);
            pending_triggers_.push(t);
          }
          launchTask();
        });
    clicked_point_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
        "clicked_point", 10, [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {
          onRvizTarget(msg->header.frame_id, msg->point.x, msg->point.y);
        });
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          onRvizTarget(msg->header.frame_id, msg->pose.position.x, msg->pose.position.y);
        });

    // ── /pick_object service ──────────────────────────────────────────────────
    // Usage:
    //   # Set which object to pick (use ros2 param set OR /trigger_pick_place topic)
    //   ros2 param set /pick_place_node target_object_id cube_red_1
    //   ros2 service call /pick_object std_srvs/srv/Trigger {}
    //
    //   # Or send object ID + trigger in one step via the topic:
    //   ros2 topic pub --once /trigger_pick_place std_msgs/msg/String '{data: "cylinder_green_2"}'
    pick_object_srv_ = create_service<std_srvs::srv::Trigger>(
        "/pick_object",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr /*req*/,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          if (running_.load()) {
            res->success = false;
            res->message = "Pick & place already running. Wait for completion.";
            RCLCPP_WARN(get_logger(), "[/pick_object] rejected: task already running.");
            return;
          }
          RCLCPP_INFO(get_logger(), "[/pick_object] service called -> launching task for '%s'.",
                      target_object_id_.c_str());
          res->success = true;
          res->message = "Pick & place started for: " + target_object_id_;
          launchTask();
        });

    std::string auto_command = "run";
    get_parameter_or("auto_command", auto_command, std::string("run"));
    if (!auto_command.empty() && auto_command != "listen") {
      double delay = 3.0;
      get_parameter_or("auto_command_delay_sec", delay, 3.0);
      auto_timer_ = create_wall_timer(
          std::chrono::milliseconds(static_cast<int>(delay * 1000.0)), [this]() {
            auto_timer_->cancel();
            launchTask();
          });
    }

    // Timer pour publier la scène dès le démarrage (appelé UNE SEULE fois)
    init_scene_timer_ = create_wall_timer(
        std::chrono::milliseconds(2000), [this]() {
          init_scene_timer_->cancel();
          std::thread([this]() {
            if (waitForMoveGroupServices()) {
              if (applyPlanningScene(buildPlanningSceneDiff())) {
                scene_initialized_.store(true);
                RCLCPP_INFO(get_logger(), "Scene initiale publiee avec succes au demarrage !");
              }
            }
          }).detach();
        });
  }

  ~PickPlaceNode() override {
    shutdown_requested_.store(true);
    preemptActiveTask();
    joinTaskThread();
  }

private:
  Eigen::Isometry3d tcpInParentIsometry() {
    if (!tcp_cache_ready_) {
      throw std::logic_error("tcpInParentIsometry: cache TCP invalide (bug interne ou refresh non verifie).");
    }
    return tcp_parent_T_tcp_;
  }

  std::string tcpIkParentLink() const {
    if (!tcp_cache_ready_) {
      throw std::logic_error("tcpIkParentLink: cache TCP invalide.");
    }
    return tcp_parent_link_;
  }

  bool refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model) {
    if (tcp_tool_frame_required_ && tcp_tool_frame_.empty()) {
      RCLCPP_ERROR(get_logger(),
                   "tcp_tool_frame_required:=true mais tcp_tool_frame est vide — definir le lien TCP URDF.");
      tcp_cache_ready_ = false;
      return false;
    }
    const std::string tool = mtc_tutorial::resolveTcpToolFrame(tcp_tool_frame_, eef_link_);
    // Source de vérité pour setFromIK : les tip frames du solveur du groupe « arm » (ex. grasp_frame).
    // Ne pas se fier seul au SRDF end_effector : un parent_link obsolète « gripper_left » casse l’IK si le
    // solveur n’est pas encore chargé et qu’on sautait la validation avant.
    std::string ik_tip_link = eef_link_;
    if (const moveit::core::JointModelGroup* arm_jmg = model->getJointModelGroup(arm_group_)) {
      if (const kinematics::KinematicsBaseConstPtr& sol = arm_jmg->getSolverInstance()) {
        if (!sol->getTipFrames().empty()) {
          ik_tip_link = sol->getTipFrames().front();
          if (!ik_tip_link.empty() && ik_tip_link[0] == '/') {
            ik_tip_link = ik_tip_link.substr(1);
          }
        } else {
          RCLCPP_WARN(get_logger(), "Solveur IK du groupe '%s' sans tip frames — fallback eef_link.", arm_group_.c_str());
        }
      } else {
        RCLCPP_WARN(get_logger(), "Pas de solveur IK pour le groupe '%s' — fallback eef_link / SRDF.", arm_group_.c_str());
      }
    }
    if (model->hasEndEffector(gripper_group_)) {
      const moveit::core::JointModelGroup* eef_jmg = model->getEndEffector(gripper_group_);
      if (eef_jmg && eef_jmg->isEndEffector()) {
        const std::string srdf_tip = eef_jmg->getEndEffectorParentGroup().second;
        if (srdf_tip != ik_tip_link) {
          RCLCPP_WARN(get_logger(),
                      "SRDF end_effector parent_link '%s' != tip solveur arm '%s' — utilisation du solveur pour MTC.",
                      srdf_tip.c_str(), ik_tip_link.c_str());
        }
      }
    }
    const auto r = mtc_tutorial::getTcpTransformForIkTipFrameFromDefaultState(model, tool, ik_tip_link);
    std::string w;
    if (!r.ok) {
      RCLCPP_ERROR(get_logger(), "getTcpTransformForIkTipFrameFromDefaultState('%s', tip='%s'): %s", tool.c_str(),
                   ik_tip_link.c_str(), r.error.c_str());
      tcp_cache_ready_ = false;
      return false;
    }
    if (tcp_warn_if_joint_not_fixed_ && !mtc_tutorial::tcpParentJointIsFixed(model, tool, &w)) {
      RCLCPP_WARN(get_logger(), "TCP '%s': %s — parent→TCP = FK à l’état articulaire par défaut (SRDF).",
                  tool.c_str(), w.c_str());
    }
    tcp_parent_link_ = ik_tip_link;
    tcp_parent_T_tcp_ = r.parent_T_tcp;
    tcp_cache_ready_ = true;
    if (!tcp_logged_once_) {
      tcp_logged_once_ = true;
      if (!grasp_ik_parent_link_.empty()) {
        RCLCPP_WARN(get_logger(),
                    "Param grasp_ik_parent_link='%s' ignoré : l’IK MoveIt n’accepte que le tip SRDF (%s).",
                    grasp_ik_parent_link_.c_str(), eef_link_.c_str());
      }
      const Eigen::AngleAxisd aa(tcp_parent_T_tcp_.linear());
      RCLCPP_INFO(get_logger(),
                  "TCP IK MoveIt: outil=%s tip_solveur_arm=%s T_tip→outil t=(%.6f,%.6f,%.6f) angle=%.6f rad axe=(%.4f,%.4f,%.4f)",
                  tool.c_str(), tcp_parent_link_.c_str(), tcp_parent_T_tcp_.translation().x(),
                  tcp_parent_T_tcp_.translation().y(), tcp_parent_T_tcp_.translation().z(), aa.angle(), aa.axis().x(),
                  aa.axis().y(), aa.axis().z());
    }
    return true;
  }

  void preemptActiveTask() {
    std::lock_guard<std::mutex> lk(active_task_mutex_);
    if (active_task_ != nullptr) {
      active_task_->preempt();
    }
  }

  void joinTaskThread() {
    std::lock_guard<std::mutex> lk(task_thread_mutex_);
    if (task_thread_.joinable() && task_thread_.get_id() != std::this_thread::get_id()) {
      task_thread_.join();
    }
  }

  void tryLaunchNextFromQueue() {
    {
      std::lock_guard<std::mutex> lk(pick_scene_mutex_);
      if (pending_triggers_.empty()) {
        return;
      }
      pending_trigger_payload_ = pending_triggers_.front();
      pending_triggers_.pop();
    }
    {
      std::lock_guard<std::mutex> lk(task_thread_mutex_);
      if (task_thread_.joinable() && task_thread_.get_id() == std::this_thread::get_id()) {
        task_thread_.detach();
      }
    }
    launchTask();
  }

  void onRvizTarget(const std::string& frame_id, double x, double y) {
    if (frame_id != base_frame_ && frame_id != "world") {
      RCLCPP_WARN(get_logger(),
                  "Target RViz ignore: frame='%s' (attendu '%s' ou 'world').", frame_id.c_str(),
                  base_frame_.c_str());
      return;
    }
    std::lock_guard<std::mutex> lock_rviz(rviz_target_mutex_);
    rviz_target_x_ = x;
    rviz_target_y_ = y;
    has_rviz_target_ = true;
    RCLCPP_INFO(get_logger(), "Nouvelle cible RViz recue: objet -> (%.3f, %.3f)", x, y);
  }

  bool applyLatestRvizTargetIfAvailable() {
    std::lock_guard<std::mutex> lock_rviz(rviz_target_mutex_);
    if (!has_rviz_target_) {
      return false;
    }
    std::lock_guard<std::mutex> lock_scene(pick_scene_mutex_);
    object_x_ = rviz_target_x_;
    object_y_ = rviz_target_y_;
    return true;
  }

  bool waitForMoveGroupServices() {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int>(move_group_ready_timeout_sec_ * 1000.0));
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (apply_scene_client_->service_is_ready() && get_scene_client_->service_is_ready()) {
        RCLCPP_INFO(get_logger(), "Services MoveIt prets: %s, %s", apply_scene_service_.c_str(),
                    get_scene_service_.c_str());
        return true;
      }
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Attente move_group (%s / %s)...", apply_scene_service_.c_str(),
                           get_scene_service_.c_str());
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    RCLCPP_ERROR(get_logger(), "Timeout: move_group non disponible (verifie le launch).");
    return false;
  }

  /// Attend la réponse d'un service sans spin_until_future_complete : le nœud est déjà dans
  /// MultiThreadedExecutor ; un second spin provoque "Node has already been added to an executor".
  template<typename ResponseT>
  bool waitForFuture(std::shared_future<std::shared_ptr<ResponseT>> fut, double timeout_sec) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok()) {
      if (fut.wait_for(std::chrono::milliseconds(20)) == std::future_status::ready) {
        return true;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
    }
    return false;
  }

  std::vector<std::string> sceneTableCollisionIds() const {
    if (!use_planning_scene_tables_) {
      return {};
    }
    // Inclut IDs mesh + fallback primitives (si mesh indisponible).
    std::vector<std::string> ids = {"table_pick", "table_place"};
    ids.reserve(20);
    for (const std::string prefix : {"table_pick", "table_place"}) {
      ids.push_back(prefix + "_top");
      ids.push_back(prefix + "_leg_0");
      ids.push_back(prefix + "_leg_1");
      ids.push_back(prefix + "_leg_2");
      ids.push_back(prefix + "_leg_3");
      ids.push_back(prefix + "_apron_front");
      ids.push_back(prefix + "_apron_back");
      ids.push_back(prefix + "_apron_left");
      ids.push_back(prefix + "_apron_right");
    }
    return ids;
  }

  /// Objets collision considérés pour ACM (mode multi = tous les slots du catalogue).
  std::vector<std::string> sceneGraspableObjectIds() const {
    if (!use_colored_shape_slots_) {
      return {target_object_id_};
    }
    std::vector<std::string> ids;
    ids.reserve(sizeof(kPickableCatalog) / sizeof(kPickableCatalog[0]));
    for (const auto& s : kPickableCatalog) {
      ids.emplace_back(s.id);
    }
    return ids;
  }

  moveit_msgs::msg::PlanningScene buildPlanningSceneDiff() {
    moveit_msgs::msg::PlanningScene scene;
    scene.is_diff = true;
    // Uniquement des ADD : évite les REMOVE sur objets absents (warnings move_group) et rejets de diff.

    const double pick_x = pick_table_x_;
    const double pick_y = pick_table_y_;
    const double place_x = place_table_x_;
    const double place_y = place_table_y_;

    bool used_mesh_tables = false;
    if (use_planning_scene_tables_) {
      used_mesh_tables = true;
      used_mesh_tables &= appendWoodTableMesh(scene, base_frame_, "table_pick", pick_x, pick_y);
      used_mesh_tables &= appendWoodTableMesh(scene, base_frame_, "table_place", place_x, place_y);
      if (!used_mesh_tables) {
        RCLCPP_WARN(get_logger(),
                    "Impossible de charger '%s': fallback vers tables primitives.",
                    kWoodTableMeshResource);
        appendWoodTable(scene, base_frame_, "table_pick", pick_x, pick_y);
        appendWoodTable(scene, base_frame_, "table_place", place_x, place_y);
      }
    }

    const double surface_z = use_planning_scene_tables_
                                 ? (used_mesh_tables ? kWoodMeshTableSurfaceZ : (kTableH + kTopThick))
                                 : (kCubeSize / 2.0 + 0.01);

    if (use_colored_shape_slots_) {
      auto add_slot = [&](const PickableSlot& s) {
        const double x = pick_table_x_ + s.dx;
        const double y = pick_table_y_ + s.dy;
        switch (s.shape) {
          case PickableShape::BOX:
          case PickableShape::TALL_BOX: {
            const double w = s.dim1 > 0.0 ? s.dim1 : kCubeSize;
            const double d = s.dim2 > 0.0 ? s.dim2 : kCubeSize;
            const double h = s.dim3 > 0.0 ? s.dim3 : kCubeSize;
            appendBox(scene, base_frame_, s.id, w, d, h, x, y, surface_z + h / 2.0);
            pushObjectColor(scene, s.id, s.cr, s.cg, s.cb);
            break;
          }
          case PickableShape::CYLINDER: {
            const double r = s.dim1 > 0.0 ? s.dim1 : 0.5 * kCubeSize;
            const double h = s.dim2 > 0.0 ? s.dim2 : kCubeSize;
            appendCylinder(scene, base_frame_, s.id, r, h, x, y, surface_z + h / 2.0, s.cr, s.cg, s.cb);
            break;
          }
          case PickableShape::SPHERE: {
            const double r = s.dim1 > 0.0 ? s.dim1 : 0.5 * kCubeSize;
            appendSphere(scene, base_frame_, s.id, r, x, y, surface_z + r, s.cr, s.cg, s.cb);
            break;
          }
          case PickableShape::CONE_BOX: {
            const double r = s.dim1 > 0.0 ? s.dim1 : 0.5 * kCubeSize;
            const double h = s.dim2 > 0.0 ? s.dim2 : kCubeSize;
            appendConePlaceholder(scene, base_frame_, s.id, r, h, x, y, surface_z + h / 2.0, s.cr, s.cg, s.cb);
            break;
          }
        }
      };

      if (!spawn_all_slots_) {
        const PickableSlot* target_slot = findPickableSlot(target_object_id_);
        if (target_slot != nullptr) {
          if (moved_objects_.find(target_object_id_) == moved_objects_.end()) {
            add_slot(*target_slot);
          } else {
            RCLCPP_INFO(get_logger(), "Objet '%s' deja deplace, on garde sa position actuelle.", target_object_id_.c_str());
          }
        } else {
          RCLCPP_WARN(get_logger(),
                      "Objet cible '%s' absent du catalogue multi-slots: insertion de tous les slots.",
                      target_object_id_.c_str());
          for (const auto& s : kPickableCatalog) {
            if (moved_objects_.find(s.id) == moved_objects_.end()) {
              add_slot(s);
            }
          }
        }
      } else {
        for (const auto& s : kPickableCatalog) {
          if (moved_objects_.find(s.id) == moved_objects_.end()) {
            add_slot(s);
          }
        }
      }
    } else {
      if (moved_objects_.find(target_object_id_) == moved_objects_.end()) {
        // Même Z que object_z_ (centre du cube) pour aligner la primitive MTC avec makeTopDownGraspPose / object_z.
        appendBox(scene, base_frame_, target_object_id_, kCubeSize, kCubeSize, kCubeSize, object_x_, object_y_,
                  object_z_);
      } else {
        RCLCPP_INFO(get_logger(), "Objet '%s' deja deplace, on garde sa position actuelle.", target_object_id_.c_str());
      }
    }

    return scene;
  }

  /// Construit un diff de sc\u00e8ne qui ne contient QUE l'objet cible \u00e0 sa position de pick initiale.
  /// Utilis\u00e9 dans runTask() quand la sc\u00e8ne est d\u00e9j\u00e0 initialis\u00e9e (evite la duplication en RViz).
  moveit_msgs::msg::PlanningScene buildSingleObjectSceneDiff(const std::string& object_id) {
    moveit_msgs::msg::PlanningScene scene;
    scene.is_diff = true;

    const double surface_z = use_planning_scene_tables_
                                 ? kWoodMeshTableSurfaceZ
                                 : (kCubeSize / 2.0 + 0.01);

    const PickableSlot* slot = findPickableSlot(object_id);
    if (slot == nullptr) {
      // Objet non catalogue: utiliser les coordonn\u00e9es courantes
      appendBox(scene, base_frame_, object_id, kCubeSize, kCubeSize, kCubeSize,
                object_x_, object_y_, object_z_);
      return scene;
    }

    const double x = pick_table_x_ + slot->dx;
    const double y = pick_table_y_ + slot->dy;
    switch (slot->shape) {
      case PickableShape::BOX:
      case PickableShape::TALL_BOX: {
        const double w = slot->dim1 > 0.0 ? slot->dim1 : kCubeSize;
        const double d = slot->dim2 > 0.0 ? slot->dim2 : kCubeSize;
        const double h = slot->dim3 > 0.0 ? slot->dim3 : kCubeSize;
        appendBox(scene, base_frame_, slot->id, w, d, h, x, y, surface_z + h / 2.0);
        pushObjectColor(scene, slot->id, slot->cr, slot->cg, slot->cb);
        break;
      }
      case PickableShape::CYLINDER: {
        const double r = slot->dim1 > 0.0 ? slot->dim1 : 0.5 * kCubeSize;
        const double h = slot->dim2 > 0.0 ? slot->dim2 : kCubeSize;
        appendCylinder(scene, base_frame_, slot->id, r, h, x, y, surface_z + h / 2.0,
                       slot->cr, slot->cg, slot->cb);
        break;
      }
      case PickableShape::SPHERE: {
        const double r = slot->dim1 > 0.0 ? slot->dim1 : 0.5 * kCubeSize;
        appendSphere(scene, base_frame_, slot->id, r, x, y, surface_z + r,
                     slot->cr, slot->cg, slot->cb);
        break;
      }
      case PickableShape::CONE_BOX: {
        const double r = slot->dim1 > 0.0 ? slot->dim1 : 0.5 * kCubeSize;
        const double h = slot->dim2 > 0.0 ? slot->dim2 : kCubeSize;
        appendConePlaceholder(scene, base_frame_, slot->id, r, h, x, y, surface_z + h / 2.0,
                              slot->cr, slot->cg, slot->cb);
        break;
      }
    }
    return scene;
  }

  static void logSolutionSegmentsRecursive(const mtc::SolutionBase* s, const std::string& indent,
                                           const rclcpp::Logger& logger) {
    if (!s) {
      return;
    }
    if (s->isFailure()) {
      RCLCPP_WARN(logger, "%s[echec] %s", indent.c_str(), s->comment().c_str());
      return;
    }
    if (const auto* st = dynamic_cast<const mtc::SubTrajectory*>(s)) {
      const auto& tr = st->trajectory();
      const size_t n = tr ? tr->getWayPointCount() : 0;
      const char* stage_name = (s->creator() != nullptr) ? s->creator()->name().c_str() : "?";
      RCLCPP_INFO(logger, "%s%s | waypoints=%zu | planner=%s | comment=%s", indent.c_str(), stage_name, n,
                  s->plannerId().c_str(), s->comment().c_str());
      return;
    }
    if (const auto* seq = dynamic_cast<const mtc::SolutionSequence*>(s)) {
      RCLCPP_INFO(logger, "%sSequence (%zu segments)", indent.c_str(), seq->solutions().size());
      for (const mtc::SolutionBase* child : seq->solutions()) {
        logSolutionSegmentsRecursive(child, indent + "  ", logger);
      }
      return;
    }
    if (const auto* wr = dynamic_cast<const mtc::WrappedSolution*>(s)) {
      logSolutionSegmentsRecursive(wr->wrapped(), indent, logger);
      return;
    }
    RCLCPP_DEBUG(logger, "%s(solution type non detaille)", indent.c_str());
  }

  bool applyPlanningScene(const moveit_msgs::msg::PlanningScene& scene) {
    auto req = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
    req->scene = scene;
    auto future = apply_scene_client_->async_send_request(req).future.share();
    if (!waitForFuture(future, 60.0)) {
      RCLCPP_ERROR(get_logger(), "apply_planning_scene: timeout (verifie move_group et l'executor)");
      return false;
    }
    const auto resp = future.get();
    if (!resp->success) {
      RCLCPP_ERROR(get_logger(), "apply_planning_scene: success=false");
      return false;
    }
    return true;
  }

  bool verifyObjectInScene(const std::string& object_id) {
    auto req = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    req->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY;
    auto future = get_scene_client_->async_send_request(req).future.share();
    if (!waitForFuture(future, 60.0)) {
      RCLCPP_ERROR(get_logger(), "get_planning_scene: timeout");
      return false;
    }
    for (const auto& co : future.get()->scene.world.collision_objects) {
      if (co.id == object_id) {
        RCLCPP_INFO(get_logger(), "Scène: objet '%s' présent (%zu primitives).", object_id.c_str(),
                    co.primitives.size());
        return true;
      }
    }
    RCLCPP_ERROR(get_logger(), "Scène: objet '%s' introuvable après apply.", object_id.c_str());
    return false;
  }

  void launchTask() {
    if (shutdown_requested_.load()) {
      return;
    }
    if (running_.exchange(true)) {
      RCLCPP_WARN(get_logger(), "Pick & place deja en cours.");
      return;
    }

    joinTaskThread();
    std::lock_guard<std::mutex> lk(task_thread_mutex_);
    task_thread_ = std::thread([this]() {
      try {
        runTask();
      } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Exception non capturee runTask(): %s", e.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "Exception non capturee runTask() (type inconnu)");
      }
      running_.store(false);
      tryLaunchNextFromQueue();
    });
  }

  void applyPickOrderFromStringUnlocked(const std::string& raw) {
    if (raw.empty()) {
      return;
    }
    if (!isValidPickObjectId(raw)) {
      RCLCPP_WARN(get_logger(),
                  "trigger_pick_place: id invalide '%s'. "
                  "Exemples valides: cube_red_1, cylinder_green_2, sphere_blue_3, box_yellow_4, cone_magenta_5",
                  raw.c_str());
      return;
    }
    target_object_id_ = raw;
    if (use_colored_shape_slots_) {
      const PickableSlot* slot = findPickableSlot(raw);
      if (slot != nullptr) {
        object_x_ = pick_table_x_ + slot->dx;
        object_y_ = pick_table_y_ + slot->dy;
        // Use the slot's dedicated place offset (unique per object type)
        place_x_ = place_table_x_ + slot->place_dx;
        place_y_ = place_table_y_ + slot->place_dy;
        RCLCPP_INFO(get_logger(),
                    "[pick_object] '%s' | pick(%.3f, %.3f) -> place(%.3f, %.3f)",
                    raw.c_str(), object_x_, object_y_, place_x_, place_y_);
      } else {
        RCLCPP_WARN(get_logger(),
                    "Objet '%s' absent du catalogue. IDs disponibles: cube_red_1, cylinder_green_2, "
                    "sphere_blue_3, box_yellow_4, cone_magenta_5",
                    raw.c_str());
      }
    }
  }

  void runTask() {
    {
      std::lock_guard<std::mutex> lk(pick_scene_mutex_);
      if (!pending_trigger_payload_.empty()) {
        applyPickOrderFromStringUnlocked(pending_trigger_payload_);
        pending_trigger_payload_.clear();
      }
    }

    RCLCPP_INFO(get_logger(), "Target object: %s", target_object_id_.c_str());

    if (use_rviz_target_pose_) {
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_for_rviz_target_sec_);
      auto next_log = std::chrono::steady_clock::now();
      while (rclcpp::ok()) {
        if (applyLatestRvizTargetIfAvailable()) {
          break;
        }
        if (wait_for_rviz_target_sec_ <= 0.0 || std::chrono::steady_clock::now() >= deadline) {
          break;
        }
        if (std::chrono::steady_clock::now() >= next_log) {
          RCLCPP_INFO(get_logger(), "Attente cible RViz (%s/goal_pose ou /clicked_point)...", base_frame_.c_str());
          next_log = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }

    if (!waitForMoveGroupServices()) {
      return;
    }

    // Initialiser la scène si ce n'est pas encore fait (premier démarrage avant le timer)
    if (!scene_initialized_.load()) {
      if (!applyPlanningScene(buildPlanningSceneDiff())) {
        return;
      }
      scene_initialized_.store(true);
    } else {
      // Scène déjà initialisée: ré-ajouter UNIQUEMENT l'objet cible s'il est absent
      // (évite la duplication visuelle en RViz lors d'appels successifs)
      if (!verifyObjectInScene(target_object_id_)) {
        RCLCPP_INFO(get_logger(), "Objet '%s' absent de la scene, re-ajout uniquement de cet objet.",
                    target_object_id_.c_str());
        if (!applyPlanningScene(buildSingleObjectSceneDiff(target_object_id_))) {
          RCLCPP_ERROR(get_logger(), "Impossible de re-ajouter '%s' dans la scene.", target_object_id_.c_str());
          return;
        }
      }
    }

    if (!verifyObjectInScene(target_object_id_)) {
      return;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    RCLCPP_INFO(get_logger(),
                "Scene tables=%s | objet '%s' (%.3f, %.3f, %.3f) -> place (%.3f, %.3f, %.3f)",
                use_planning_scene_tables_ ? "oui" : "non", target_object_id_.c_str(), object_x_, object_y_, object_z_,
                place_x_, place_y_, place_z_);
    RCLCPP_INFO(get_logger(), "Group arm='%s' eef='%s' IK link='%s' attach='%s'", arm_group_.c_str(),
                gripper_group_.c_str(), eef_link_.c_str(), attach_link_.c_str());
    RCLCPP_INFO(get_logger(),
                "Prise — centre boite collision (base_link): (%.4f, %.4f, %.4f) m ; "
                "attache objet sur lien URDF '%s' (origine de ce lien = point de fixation MoveIt). "
                "IK grasp MTC = centre de la primitive collision de l'objet ; fallback MoveTo = centre + "
                "grasp_z_offset (haut cube) + grasp_goal_bias_*.",
                object_x_, object_y_, object_z_, attach_link_.c_str());

    mtc_tutorial::MtcPlanningTask task;
    try {
      task = createTask();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Creation tache MTC refusee: %s", e.what());
      return;
    }
    struct ActiveTaskScope {
      PickPlaceNode* self;
      explicit ActiveTaskScope(PickPlaceNode* node, mtc_tutorial::MtcPlanningTask* task_ptr) : self(node) {
        std::lock_guard<std::mutex> lk(self->active_task_mutex_);
        self->active_task_ = task_ptr;
      }
      ~ActiveTaskScope() {
        std::lock_guard<std::mutex> lk(self->active_task_mutex_);
        self->active_task_ = nullptr;
      }
    } active_scope(this, &task);

    RCLCPP_INFO(get_logger(), "Debut planification MTC...");
    std::atomic<bool> planning_done{false};
    std::thread heartbeat([&]() {
      int n = 0;
      while (!planning_done.load() && rclcpp::ok()) {
        std::this_thread::sleep_for(std::chrono::seconds(10));
        if (planning_done.load()) {
          break;
        }
        ++n;
        RCLCPP_INFO(get_logger(), "MTC planification en cours... (%d x 10s)", n);
      }
    });
    moveit::core::MoveItErrorCode plan_result{moveit::core::MoveItErrorCode::FAILURE};
    try {
      plan_result = task.planWithIkReassert(1, tcpInParentIsometry(), grasp_ik_tool_in_tip_for_reassert_,
                                            tcpIkParentLink(), target_object_id_);
    } catch (const mtc::InitStageException& e) {
      RCLCPP_ERROR_STREAM(get_logger(), e);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Exception pendant planification MTC: %s", e.what());
    }
    planning_done = true;
    if (heartbeat.joinable()) {
      heartbeat.join();
    }
    if (!plan_result) {
      RCLCPP_ERROR(get_logger(), "Echec planification MTC (plan retourne false).");
      const auto& fails = task.failures();
      size_t i = 0;
      for (const auto& f : fails) {
        if (i++ >= 24) {
          break;
        }
        if (f && f->isFailure()) {
          RCLCPP_WARN(get_logger(), "  echec MTC [%zu]: %s", i, f->comment().c_str());
        }
      }
      if (force_motion_on_failure_) {
        RCLCPP_WARN(get_logger(),
                    "Fallback active: mouvement articulaire force (sans saisie) pour verifier le bras.");
        executeForcedArmMotion();
      }
      return;
    }

    const size_t n_sol = task.solutions().size();
    RCLCPP_INFO(get_logger(), "Planification MTC: %zu solution(s), %zu echec(s) enregistre(s).", n_sol,
                task.failures().size());
    if (n_sol == 0) {
      RCLCPP_ERROR(get_logger(), "Aucune solution MTC (liste vide).");
      return;
    }

    RCLCPP_INFO(get_logger(), "Detail segments (waypoints par sous-trajectoire):");
    logSolutionSegmentsRecursive(task.solutions().front().get(), "", get_logger());

    RCLCPP_INFO(get_logger(), "Execution via ExecuteTaskSolution...");
    task.introspection().publishSolution(*task.solutions().front());
    const auto result = task.execute(*task.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(get_logger(), "Echec execution MTC (code=%d).", result.val);
      if (force_motion_on_failure_) {
        executeForcedArmMotion();
      }
      return;
    }
    RCLCPP_INFO(get_logger(), "Pick & place termine avec succes.");
    moved_objects_.insert(target_object_id_);
  }

  void executeForcedArmMotion() {
    mtc_tutorial::MtcPlanningTask fallback;
    fallback.stages()->setName("force_arm_motion");
    fallback.loadRobotModel(shared_from_this());
    if (!refreshTcpFromModel(fallback.getRobotModel())) {
      RCLCPP_ERROR(get_logger(), "Fallback force_arm_motion abandonne: TCP invalide (pas de planification IK).");
      return;
    }
    fallback.setProperty("group", arm_group_);
    mtc::TrajectoryExecutionInfo fallback_exec_info;
    fallback_exec_info.controller_names = {"arm_controller"};
    fallback.setProperty("trajectory_execution_info", fallback_exec_info);

    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    pipeline->setPlannerId("RRTConnectkConfigDefault");
    pipeline->setTimeout(15.0);
    pipeline->setMaxVelocityScalingFactor(0.5);
    pipeline->setMaxAccelerationScalingFactor(0.5);

    auto joint_interp = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    joint_interp->setMaxVelocityScalingFactor(0.6);
    joint_interp->setMaxAccelerationScalingFactor(0.6);

    fallback.add(std::make_unique<mtc::stages::CurrentState>("current state"));

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("force open gripper", joint_interp);
      stage->setGroup(gripper_group_);
      stage->setGoal(gripper_open_pose_);
      fallback.add(std::move(stage));
    }

    std::map<std::string, double> force_pose{
        {"joint_1", 1.10},
        {"joint_2", -0.55},
        {"joint_3", 0.65},
        {"joint_4", -0.95},
        {"joint_5", 0.25},
        {"joint_6", 0.20},
    };

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("force pose", joint_interp);
      stage->setGroup(arm_group_);
      stage->setGoal(force_pose);
      fallback.add(std::move(stage));
    }

    // Relacher les collisions (main/bras ↔ objet) avant de descendre :
    // sinon MoveTo(..., IK) peut échouer avec GOAL_STATE_INVALID / IK impossible.
    {
      auto stage =
          std::make_unique<mtc::stages::ModifyPlanningScene>("force allow collision (hand,object)");
      const std::vector<std::string> table_ids = sceneTableCollisionIds();

      const auto hand_links = fallback.getRobotModel()
                                   ->getJointModelGroup(gripper_group_)
                                   ->getLinkModelNamesWithCollisionGeometry();
      const auto arm_links =
          fallback.getRobotModel()->getJointModelGroup(arm_group_)->getLinkModelNamesWithCollisionGeometry();

      stage->allowCollisions(target_object_id_, hand_links, true);
      stage->allowCollisions(target_object_id_, arm_links, true);

      // Liens outil / attache : ne pas bloquer l'objectif IK.
      stage->allowCollisions(target_object_id_, std::vector<std::string>{eef_link_, attach_link_}, true);

      if (!table_ids.empty()) {
        stage->allowCollisions(table_ids, arm_links, true);
        stage->allowCollisions(table_ids, hand_links, true);
        stage->allowCollisions(target_object_id_, table_ids, true);
      }

      fallback.add(std::move(stage));
    }

    // Descendre précisément l'EEF (grasp_frame) au niveau du cube.
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("descend to object level", pipeline);
      stage->setGroup(arm_group_);
      stage->setIKFrame(tcpInParentIsometry(), tcpIkParentLink());
      stage->setGoal(makeTopDownGraspPose(base_frame_, object_x_, object_y_, object_z_,
                                          use_planning_scene_tables_, grasp_goal_bias_x_, grasp_goal_bias_y_,
                                          grasp_goal_bias_z_));
      fallback.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("force close gripper", joint_interp);
      stage->setGroup(gripper_group_);
      stage->setGoal(gripper_close_pose_);
      fallback.add(std::move(stage));
    }

    // Attache l'objet sur grasp_frame (centre fixe entre les doigts) pour garder un IK/place stable.
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("force attach object");
      stage->attachObject(target_object_id_, attach_link_);
      fallback.add(std::move(stage));
    }

    // Désactivation du back home dans le fallback pour éviter le retour à la position initiale
    // {
    //   auto stage = std::make_unique<mtc::stages::MoveTo>("back home", joint_interp);
    //   stage->setGroup(arm_group_);
    //   stage->setGoal(arm_home_pose_);
    //   fallback.add(std::move(stage));
    // }

    try {
      if (!fallback.planWithIkReassert(1, tcpInParentIsometry(), grasp_ik_tool_in_tip_for_reassert_, tcpIkParentLink(),
                                       target_object_id_) ||
          fallback.solutions().empty()) {
        RCLCPP_ERROR(get_logger(), "Fallback force_arm_motion: planification impossible.");
        return;
      }
    } catch (const mtc::InitStageException& e) {
      RCLCPP_ERROR_STREAM(get_logger(), e);
      return;
    }
    fallback.introspection().publishSolution(*fallback.solutions().front());
    const auto result = fallback.execute(*fallback.solutions().front());
    if (result.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_INFO(get_logger(), "Fallback force_arm_motion execute avec succes.");
    } else {
      RCLCPP_ERROR(get_logger(), "Fallback force_arm_motion echec (code=%d).", result.val);
    }
  }

  mtc_tutorial::MtcPlanningTask createTask() {
    const std::vector<std::string> table_ids = sceneTableCollisionIds();

    mtc_tutorial::MtcPlanningTask task;
    task.stages()->setName("pick_place");
    task.loadRobotModel(shared_from_this());
    if (!refreshTcpFromModel(task.getRobotModel())) {
      throw std::runtime_error(
          "TCP: lecture FK depuis robot_description impossible — verifier eef_link, tcp_tool_frame, URDF/SRDF.");
    }
    task.setProperty("planning_time", planning_time_);
    mtc::TrajectoryExecutionInfo exec_info;
    exec_info.controller_names = {"arm_controller"};
    task.setProperty("trajectory_execution_info", exec_info);

    task.setProperty("group", arm_group_);
    task.setProperty("eef", gripper_group_);
    // Ne pas task.setProperty("ik_frame", …) : exposé aux enfants, il peut se propager sur l’interface MTC
    // et écraser le tip IK (ex. SRDF gripper_left vs solveur grasp_frame).

    auto pipeline = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    pipeline->setPlannerId("RRTConnectkConfigDefault");
    pipeline->setTimeout(45.0);
    pipeline->setMaxVelocityScalingFactor(0.5);
    pipeline->setMaxAccelerationScalingFactor(0.5);

    auto joint_interp = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    joint_interp->setMaxVelocityScalingFactor(0.5);
    joint_interp->setMaxAccelerationScalingFactor(0.5);

    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    // Pas trop grand : assez de points sur ~10 cm (>= 10 pour l'interpolation MoveIt).
    cartesian->setStepSize(0.007);
    // Defaut MTC jump_threshold=1.5 active un test qui exige >= 10 etats → "trajectory too short"
    // sur des segments courts. Desactiver le test (comme mtc_node.cpp du paquet).
    cartesian->setJumpThreshold(0.0);
    cartesian->setMaxVelocityScalingFactor(0.35);
    cartesian->setMaxAccelerationScalingFactor(0.35);

    // Soulèvement vertical : bras court / singularités → computeCartesianPath n'atteint pas 100 %.
    // Solveur dédié avec min_fraction bas + distance min réaliste (évite min_distance not reached).
    auto cartesian_lift = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_lift->setStepSize(0.01);
    cartesian_lift->setJumpThreshold(0.0);
    cartesian_lift->setMaxVelocityScalingFactor(0.30);
    cartesian_lift->setMaxAccelerationScalingFactor(0.30);
    cartesian_lift->setMinFraction(0.30);

    mtc::Stage* current_state_ptr = nullptr;
    {
      auto stage = std::make_unique<mtc::stages::CurrentState>("current state");
      stage->setTimeout(30.0);
      current_state_ptr = stage.get();
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow table collisions");
      // link_6 : collision poignet/table ; eef_link_ : TCP (souvent grasp_frame), distinct du tip SRDF.
      const std::vector<std::string> table_touch_links = {"link_4", "link_5", "link_6", eef_link_, attach_link_,
                                                          "gripper_left", "gripper_right"};

      if (!table_ids.empty()) {
        stage->allowCollisions(table_ids, table_touch_links, true);
        stage->allowCollisions(target_object_id_, table_ids, true);
      }

      const auto hand_links = task.getRobotModel()
                                  ->getJointModelGroup(gripper_group_)
                                  ->getLinkModelNamesWithCollisionGeometry();
      const auto arm_links = task.getRobotModel()
                                 ->getJointModelGroup(arm_group_)
                                 ->getLinkModelNamesWithCollisionGeometry();
      for (const auto& object_id : sceneGraspableObjectIds()) {
        stage->allowCollisions(object_id, hand_links, true);
        stage->allowCollisions(object_id, arm_links, true);
      }
      stage->allowCollisions(sceneGraspableObjectIds(), table_touch_links, true);

      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open gripper", joint_interp);
      stage->setGroup(gripper_group_);
      stage->setGoal(gripper_open_pose_);
      task.add(std::move(stage));
    }

    // Connect : uniquement le bras (évite merge multi-segments et timestamps dupliqués sur arm_controller).
    // Le MoveTo « open gripper » sur le groupe gripper ouvre joint_7_left/right avant cette étape.
    {
      mtc::stages::Connect::GroupPlannerVector planners = {{arm_group_, pipeline}};
      auto stage = std::make_unique<mtc::stages::Connect>("move to pick", planners);
      stage->setTimeout(90.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    mtc::Stage* attach_object_stage = nullptr;
    {
      auto pick = std::make_unique<mtc::SerialContainer>("pick object");
      task.properties().exposeTo(pick->properties(), {"eef", "group"});
      pick->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});

      // 1) Approche verticale : descente depuis le dessus en -Z monde.
      //    BACKWARD + (-Z monde) => pré-saisie = pose grasp + approach_distance * (+Z) = AU-DESSUS.
      if (enable_approach_stage_) {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian);
        stage->restrictDirection(mtc::stages::MoveRelative::BACKWARD);
        stage->setGroup(arm_group_);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", eef_link_);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        const double min_approach = std::max(0.015, approach_distance_ * 0.25);
        const double max_approach = std::max(0.05, approach_distance_);
        stage->setMinMaxDistance(min_approach, max_approach);
        stage->setIKFrame(tcpInParentIsometry(), tcpIkParentLink());
        // Direction en repère MONDE : -Z = descente vers le bas.
        // BACKWARD => le pré-grasp est obtenu en remontant de approach_distance au-dessus de l'objet.
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = base_frame_;  // repère monde
        vec.vector.z = -1.0;               // descente verticale
        stage->setDirection(vec);
        stage->setTimeout(10.0);
        pick->insert(std::move(stage));
      }

      // 2) Générer la pose de grasp : UNE seule orientation (angle_delta=0) pour éviter l'oscillation.
      //    GenerateGraspPose tourne autour de l'axe Z de l'objet ; avec angle_delta=0, une seule
      //    orientation est tentée → pas de bascule entre 4 configurations bras inversé/côté.
      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose(gripper_open_pose_);
        stage->setObject(target_object_id_);
        stage->setMonitoredStage(current_state_ptr);
        // angle_delta doit être > 0. On le met > 2*PI pour ne générer qu'une seule orientation.
        stage->setAngleDelta(10.0);

        // MTC ComputeIK : tip = grasp_frame (position_only_ik actif dans kinematics.yaml).
        const Eigen::Isometry3d tcp_in_gripper = tcpInParentIsometry();
        Eigen::Isometry3d tool_tune = Eigen::Isometry3d::Identity();
        const Eigen::Quaterniond q_tune =
            Eigen::AngleAxisd(grasp_ik_tool_tune_rpy_[2], Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(grasp_ik_tool_tune_rpy_[1], Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(grasp_ik_tool_tune_rpy_[0], Eigen::Vector3d::UnitX());
        tool_tune.linear() = q_tune.toRotationMatrix();
        tool_tune.translation().y() = grasp_center_y_offset_;
        tool_tune.translation().z() = grasp_center_z_offset_;

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(32);
        wrapper->setMinSolutionDistance(0.05);
        wrapper->setIgnoreCollisions(true);
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        grasp_ik_tool_in_tip_for_reassert_ = tcp_in_gripper * tool_tune;
        wrapper->setIKFrame(grasp_ik_tool_in_tip_for_reassert_, tcpIkParentLink());
        pick->insert(std::move(wrapper));
      }

      // 3) Fermeture pince puis attache logique de l'objet.
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (close hand)");
        const auto hand_links = task.getRobotModel()
                                    ->getJointModelGroup(gripper_group_)
                                    ->getLinkModelNamesWithCollisionGeometry();
        const auto arm_links = task.getRobotModel()
                                   ->getJointModelGroup(arm_group_)
                                   ->getLinkModelNamesWithCollisionGeometry();
        stage->allowCollisions(target_object_id_, hand_links, true);
        stage->allowCollisions(target_object_id_, arm_links, true);
        stage->allowCollisions("gripper_left", "gripper_right", true);
        const std::vector<std::string> pick_touch_links = {"link_4", "link_5", "link_6", "gripper_left",
                                                            "gripper_right", eef_link_, attach_link_};
        if (!table_ids.empty()) {
          stage->allowCollisions(target_object_id_, table_ids, true);
          stage->allowCollisions(table_ids, pick_touch_links, true);
        }
        stage->allowCollisions(target_object_id_, pick_touch_links, true);
        pick->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", joint_interp);
        stage->setGroup(gripper_group_);
        stage->setGoal(gripper_close_pose_);
        pick->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
        stage->attachObject(target_object_id_, attach_link_);
        if (!table_ids.empty()) {
          stage->allowCollisions(target_object_id_, table_ids, true);
        }
        attach_object_stage = stage.get();
        pick->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_lift);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        const double max_lift = std::min(lift_distance_, 0.12);
        // Ne pas exiger >= 50 % de lift_distance en minimum (souvent inatteignable en +Z base_link).
        const double min_lift = std::min(0.045, max_lift * 0.40);
        stage->setMinMaxDistance(std::max(0.025, min_lift), std::max(min_lift + 0.015, max_lift));
        stage->setIKFrame(tcpInParentIsometry(), tcpIkParentLink());
        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = base_frame_;
        vec.vector.z = 1.0;
        stage->setDirection(vec);
        pick->insert(std::move(stage));
      }

      task.add(std::move(pick));
    }

    {
      mtc::stages::Connect::GroupPlannerVector planners = {{arm_group_, pipeline}};
      auto stage = std::make_unique<mtc::stages::Connect>("move to place", planners);
      stage->setTimeout(90.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    {
      auto place = std::make_unique<mtc::SerialContainer>("place object");
      task.properties().exposeTo(place->properties(), {"eef", "group"});
      place->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});

      {
        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->setObject(target_object_id_);
        // Pose cible : quaternion unitaire explicite (repère base).
        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.frame_id = base_frame_;
        target_pose.pose.position.x = place_x_;
        target_pose.pose.position.y = place_y_;
        // Remonter legerement la cible de depot: evite les echec IK/collisions au ras du sol.
        target_pose.pose.position.z = place_z_ + place_height_offset_;
        target_pose.pose.orientation.x = 0.0;
        target_pose.pose.orientation.y = 0.0;
        target_pose.pose.orientation.z = 0.0;
        target_pose.pose.orientation.w = 1.0;
        stage->setPose(target_pose);
        // Plus de variantes : rotations Z (boîte carrée) + retournement optionnel.
        stage->properties().set("allow_z_flip", true);
        stage->setMonitoredStage(attach_object_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(64);
        wrapper->setMinSolutionDistance(0.0);
        wrapper->setIgnoreCollisions(true);
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, {"eef", "group"});
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        wrapper->setIKFrame(target_object_id_);
        place->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", joint_interp);
        stage->setGroup(gripper_group_);
        stage->setGoal(gripper_open_pose_);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
        stage->detachObject(target_object_id_, attach_link_);
        place->insert(std::move(stage));
      }

      task.add(std::move(place));
    }

    // Retour à la position initiale après le pick and place
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("return home", joint_interp);
      stage->setGroup(arm_group_);
      stage->setGoal(arm_home_pose_);
      task.add(std::move(stage));
    }
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open gripper after home", joint_interp);
      stage->setGroup(gripper_group_);
      stage->setGoal(gripper_open_pose_);
      task.add(std::move(stage));
    }

    return task;
  }

  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_scene_client_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_scene_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trigger_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr clicked_point_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pick_object_srv_;
  rclcpp::TimerBase::SharedPtr auto_timer_;
  rclcpp::TimerBase::SharedPtr init_scene_timer_;
  std::atomic<bool> running_{false};
  std::atomic<bool> shutdown_requested_{false};
  std::atomic<bool> scene_initialized_{false};  ///< true after first full buildPlanningSceneDiff()
  std::thread task_thread_;
  std::mutex task_thread_mutex_;
  std::mutex active_task_mutex_;
  mtc_tutorial::MtcPlanningTask* active_task_{nullptr};

  std::string arm_group_;
  std::string gripper_group_;
  std::string finger_right_group_;
  std::string arm_home_pose_;
  std::string gripper_open_pose_;
  std::string gripper_close_pose_;
  double gripper_open_joint_value_{0.02};
  double gripper_close_joint_value_{0.006};
  std::string base_frame_;
  std::string eef_link_;
  std::string attach_link_;
  std::string target_object_id_;
  bool use_colored_shape_slots_{false};
  bool spawn_all_slots_{false};
  bool use_planning_scene_tables_{false};
  std::mutex pick_scene_mutex_;
  std::string pending_trigger_payload_;
  std::queue<std::string> pending_triggers_;
  std::set<std::string> moved_objects_;
  std::string apply_scene_service_;
  std::string get_scene_service_;
  double move_group_ready_timeout_sec_{120.0};
  double pick_table_x_{0.28};
  double pick_table_y_{0.20};
  double object_x_{0.28};
  double object_y_{0.20};
  double place_table_x_{0.28};
  double place_table_y_{-0.20};
  double object_z_{kWoodMeshTableSurfaceZ + kCubeSize / 2.0};
  double approach_distance_{0.10};
  bool enable_approach_stage_{false};
  double lift_distance_{0.10};
  double velocity_scaling_{0.5};
  double planning_time_{10.0};
  double grasp_center_z_offset_{0.0};
  double grasp_center_y_offset_{0.0};
  double grasp_goal_bias_x_{0.0};
  double grasp_goal_bias_y_{0.0};
  double grasp_goal_bias_z_{0.0};
  std::array<double, 3> grasp_ik_tool_tune_rpy_{{ 0.0, 0.0, 0.0 }};
  std::string grasp_ik_parent_link_;
  std::string tcp_tool_frame_;
  bool tcp_tool_frame_required_{ false };
  bool tcp_warn_if_joint_not_fixed_{ true };
  std::string tcp_parent_link_;
  Eigen::Isometry3d tcp_parent_T_tcp_{ Eigen::Isometry3d::Identity() };
  /// Conservé pour reassertMtcToolIkAfterInit (post task.init()).
  Eigen::Isometry3d grasp_ik_tool_in_tip_for_reassert_{ Eigen::Isometry3d::Identity() };
  bool tcp_cache_ready_{ false };
  bool tcp_logged_once_{ false };
  double place_x_{0.30};
  double place_y_{-0.15};
  double place_z_{kWoodMeshTableSurfaceZ + kCubeSize / 2.0};
  double place_height_offset_{0.015};
  bool use_rviz_target_pose_{true};
  bool force_motion_on_failure_{false};
  double wait_for_rviz_target_sec_{0.0};
  std::mutex rviz_target_mutex_;
  bool has_rviz_target_{false};
  double rviz_target_x_{0.22};
  double rviz_target_y_{0.12};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<PickPlaceNode>(options);
  // Plusieurs threads : task.plan() tourne dans un thread détaché et MoveIt/MTC
  // peut avoir besoin de traiter des callbacks du même nœud en parallèle.
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 8u);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
