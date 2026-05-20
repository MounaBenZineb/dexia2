#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <mutex>
#include <regex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include "mtc_tutorial/mtc_ik_reinit.hpp"
#include "mtc_tutorial/tcp_ik_frame.hpp"
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

namespace mtc = moveit::task_constructor;

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");

namespace {
struct TableRegion {
  double min_x;
  double max_x;
  double min_y;
  double max_y;
};

constexpr const char* kArmGroup = "arm";
constexpr const char* kHandGroup = "gripper";
constexpr const char* kHandFrame = "grasp_frame";
constexpr const char* kWorldFrame = "base_link";
constexpr double kGripperOpen = 0.015;
constexpr double kGripperClosed = 0.0;
constexpr double kBaseWorldX = 0.0;
constexpr double kBaseWorldY = 0.0;
constexpr double kBaseWorldZ = 0.0;
constexpr double kGripObjectOffsetZ = 0.01;
constexpr double kApproachLiftOffsetZ = 0.05;

// ============================================================
// V8: tables devant le robot (aligne robot_hri/scene_node.py)
//   Pick  = X=0.30, Y=+0.15 — pieds hors du cylindre base_link (r=0.12)
//   Place = X=0.30, Y=-0.15
// ============================================================
constexpr TableRegion kPickRegion{ 0.0, 1.0, 0.0, 0.8 };
constexpr TableRegion kPlaceRegion{ 0.0, 1.0, -0.8, 0.0 };

// Slots de saisie (Pick) — +0.10 en X vs ancienne table (0.20) pour sync scene_node
constexpr std::array<std::array<double, 2>, 6> kPickSlots{ {
    { 0.27, 0.18 },
    { 0.33, 0.18 },
    { 0.27, 0.12 },
    { 0.33, 0.12 },
    { 0.30, 0.15 },
    { 0.28, 0.15 },
} };

// Slots de depot (Place) — sync scene_node place_x=0.30
constexpr std::array<std::array<double, 2>, 6> kPlaceSlots{ {
    { 0.27, -0.12 },
    { 0.33, -0.12 },
    { 0.27, -0.18 },
    { 0.33, -0.18 },
    { 0.30, -0.15 },
    { 0.28, -0.15 },
} };

constexpr std::array<double, 4> kDirectGripOffsetsZ{ {
    kGripObjectOffsetZ,
    0.015,
    0.025,
    0.03,
} };
constexpr std::array<double, 3> kApproachOffsetsZ{ {
    kApproachLiftOffsetZ,
    0.06,
    0.03,
} };

// Alignment constants synchronized with robot_hri/scene_node.py (pick_x=0.30)
constexpr double kPickZoneYMax = 0.50; // was 0.25
constexpr double kPlaceCenterX = 0.30;
constexpr double kPlaceCenterY = -0.15;
constexpr double kPlaceLaneOffset = 0.0;

constexpr double kGraspApproachMin = 0.03;
constexpr double kGraspApproachMax = 0.15;
constexpr double kLiftMin = 0.03;
constexpr double kLiftMax = 0.12;
constexpr double kRetreatMin = 0.03;
constexpr double kRetreatMax = 0.12;

// IDs des CollisionObject dans scene_node.py (pas des liens URDF — ne pas les mettre dans le SRDF).
constexpr std::array<const char*, 10> kSceneTableCollisionIds{ {
    "table_pick_top",
    "table_place_top",
    "table_pick_leg_0",
    "table_pick_leg_1",
    "table_pick_leg_2",
    "table_pick_leg_3",
    "table_place_leg_0",
    "table_place_leg_1",
    "table_place_leg_2",
    "table_place_leg_3",
} };

// Objets saisissables (scene_node.py) — pour Connect OMPL quand le bras croise d'autres pieces sur la table.
constexpr std::array<const char*, 4> kPickableObjectIds{ {
    "box_blue_1",
    "box_red_5",
    "circle_blue_4",
    "circle_red_0",
} };

// OMPL (Connect) utilise la scene + ACM : sans tables ici, objectifs pres du plateau restent
// "Invalid goal state" (table_pick_top vs link_5). Sans paires pickable-pickable, trajet avec
// objet attache heurte les voisins (circle_red vs box_blue attache).
inline void appendConnectAcmPickApproach(mtc::stages::ModifyPlanningScene* st,
                                         const std::vector<std::string>& robot_links_vs_tables)
{
  for (const char* tbl : kSceneTableCollisionIds) {
    st->allowCollisions(std::string(tbl), true);
    for (const auto& link : robot_links_vs_tables) {
      st->allowCollisions(link, tbl, true);
    }
  }
  for (const char* oid : kPickableObjectIds) {
    for (const auto& link : robot_links_vs_tables) {
      st->allowCollisions(link, oid, true);
    }
    for (const char* tbl : kSceneTableCollisionIds) {
      st->allowCollisions(std::string(oid), tbl, true);
    }
  }
}

inline void appendConnectAcmPlaceTransit(mtc::stages::ModifyPlanningScene* st,
                                          const std::vector<std::string>& robot_links_vs_tables)
{
  appendConnectAcmPickApproach(st, robot_links_vs_tables);
  for (const char* a : kPickableObjectIds) {
    for (const char* b : kPickableObjectIds) {
      if (std::strcmp(a, b) != 0) {
        st->allowCollisions(std::string(a), std::string(b), true);
      }
    }
  }
}
}  // namespace

class MTCTaskNode : public rclcpp::Node {
public:
  explicit MTCTaskNode(const rclcpp::NodeOptions& options)
      : Node("mtc_node", options)
  {
    // Reliable volatile: compatible avec ros2 topic pub (pas transient_local par defaut).
    rclcpp::QoS trigger_qos(10);
    trigger_qos.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    trigger_sub_ = create_subscription<std_msgs::msg::String>(
        "trigger_pick_place", trigger_qos,
        std::bind(&MTCTaskNode::triggerCallback, this, std::placeholders::_1));
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 20,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(joint_state_mutex_);
          latest_joint_state_ = *msg;
        });

    status_pub_ = create_publisher<std_msgs::msg::String>("robot_status", 10);
    arm_traj_pub_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(
        "/arm_controller/joint_trajectory", 10);
    gripper_client_ =
        rclcpp_action::create_client<control_msgs::action::GripperCommand>(
            this, "/gripper_controller/gripper_cmd");
    ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");

    publishStatus("init");
    tcp_tool_frame_ = declare_parameter<std::string>("tcp_tool_frame", "");
    tcp_tool_frame_required_ = declare_parameter<bool>("tcp_tool_frame_required", false);
    tcp_warn_nonfixed_ = declare_parameter<bool>("tcp_warn_if_joint_not_fixed", true);
    grasp_ik_tool_tune_roll_ = declare_parameter<double>("grasp_ik_tool_tune_roll", 0.0);
    grasp_ik_tool_tune_pitch_ = declare_parameter<double>("grasp_ik_tool_tune_pitch", 0.0);
    grasp_ik_tool_tune_yaw_ = declare_parameter<double>("grasp_ik_tool_tune_yaw", 0.0);
    grasp_ik_tool_tune_z_ = declare_parameter<double>("grasp_ik_tool_tune_z", 0.0);
    RCLCPP_INFO(LOGGER, "MTC Node pret (arm=%s, gripper=%s, eef=%s, tcp_tool_frame='%s' required=%s)", kArmGroup,
                kHandGroup, kHandFrame, tcp_tool_frame_.c_str(), tcp_tool_frame_required_ ? "true" : "false");

    // Auto-execution via parametre ROS (contourne les problemes de QoS topic)
    std::string auto_cmd = "";
    if (has_parameter("auto_command")) {
      auto_cmd = get_parameter("auto_command").as_string();
    } else {
      auto_cmd = declare_parameter<std::string>("auto_command", "");
    }
    if (!auto_cmd.empty() && auto_cmd != "listen") {
      double delay_sec = 2.0;
      if (has_parameter("auto_command_delay_sec")) {
        delay_sec = get_parameter("auto_command_delay_sec").as_double();
      } else {
        delay_sec = declare_parameter<double>("auto_command_delay_sec", 2.0);
      }
      if (delay_sec < 0.0) {
        delay_sec = 0.0;
      }
      const auto delay_ns = static_cast<int64_t>(delay_sec * 1e9);
      RCLCPP_INFO(LOGGER, "auto_command detecte: '%s' -> execution dans %.1fs",
                  auto_cmd.c_str(), delay_sec);
      // Timer one-shot : laisse move_group + scene se stabiliser avant pick&place
      auto_timer_ = create_wall_timer(
          std::chrono::nanoseconds(delay_ns),
          [this, auto_cmd]() {
            auto_timer_->cancel();  // one-shot
            auto msg = std::make_shared<std_msgs::msg::String>();
            msg->data = auto_cmd;
            triggerCallback(msg);
          });
    }
  }

private:
  struct Command {
    std::string shape;
    std::string color;
    std::string direction;
    std::string object_id;
  };

  static std::string toLower(std::string value)
  {
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
  }

  static std::vector<std::string> splitByPipe(const std::string& input)
  {
    std::vector<std::string> parts;
    std::size_t begin = 0;
    while (begin <= input.size()) {
      const auto sep = input.find('|', begin);
      if (sep == std::string::npos) {
        parts.push_back(input.substr(begin));
        break;
      }
      parts.push_back(input.substr(begin, sep - begin));
      begin = sep + 1;
    }
    return parts;
  }

  static Command parseCommand(const std::string& raw)
  {
    Command cmd;
    cmd.shape = "all";
    cmd.color = "any";
    cmd.direction = "right";
    cmd.object_id.clear();

    const auto tokens = splitByPipe(toLower(raw));
    if (!tokens.empty() && !tokens[0].empty()) {
      static const std::regex object_pattern("^([a-z]+)_([a-z]+)(_[0-9]+)?$");
      if (std::regex_match(tokens[0], object_pattern)) {
        cmd.object_id = tokens[0];
      } else {
        cmd.shape = tokens[0];
      }
    }
    if (tokens.size() > 1 && !tokens[1].empty()) {
      cmd.color = tokens[1];
    }
    if (tokens.size() > 2 && !tokens[2].empty()) {
      cmd.direction = tokens[2];
    }

    if (cmd.shape != "all" && cmd.shape != "circle" && cmd.shape != "box" &&
        cmd.shape != "cylinder" && cmd.shape != "triangle") {
      cmd.shape = "all";
    }

    if (cmd.color != "any" && cmd.color != "red" && cmd.color != "blue" &&
        cmd.color != "green" && cmd.color != "yellow") {
      cmd.color = "any";
    }

    if (cmd.direction != "left" && cmd.direction != "right") {
      cmd.direction = "right";
    }

    return cmd;
  }

  static bool isPickableObjectId(const std::string& object_id)
  {
    static const std::regex pattern("^(circle|box|cylinder|triangle)_(red|blue|green|yellow)_[0-9]+$");
    return std::regex_match(object_id, pattern);
  }

  static bool matchesRequest(const std::string& object_id, const Command& cmd)
  {
    if (!cmd.object_id.empty()) {
      return object_id == cmd.object_id;
    }

    static const std::regex pattern("^(circle|box|cylinder|triangle)_(red|blue|green|yellow)_[0-9]+$");
    std::smatch match;
    if (!std::regex_match(object_id, match, pattern) || match.size() < 3) {
      return false;
    }

    const std::string shape = match[1];
    const std::string color = match[2];

    const bool shape_ok = (cmd.shape == "all" || cmd.shape == shape);
    const bool color_ok = (cmd.color == "any" || cmd.color == color);
    return shape_ok && color_ok;
  }

  static geometry_msgs::msg::Pose identityPose()
  {
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    return pose;
  }

  static geometry_msgs::msg::Point objectCenterWorld(const moveit_msgs::msg::CollisionObject& object)
  {
    geometry_msgs::msg::Point center = object.pose.position;
    if (!object.primitive_poses.empty()) {
      center.x += object.primitive_poses.front().position.x;
      center.y += object.primitive_poses.front().position.y;
      center.z += object.primitive_poses.front().position.z;
    }

    if (object.header.frame_id == "base_link") {
      center.x += kBaseWorldX;
      center.y += kBaseWorldY;
      center.z += kBaseWorldZ;
    }

    return center;
  }

  static bool isInsideRegion(const geometry_msgs::msg::Point& point, const TableRegion& region)
  {
    return point.x >= region.min_x && point.x <= region.max_x &&
           point.y >= region.min_y && point.y <= region.max_y;
  }

  static const TableRegion& sourceRegionForDirection(const std::string& direction)
  {
    return (direction == "left") ? kPickRegion : kPlaceRegion;
  }

  static const TableRegion& targetRegionForDirection(const std::string& direction)
  {
    return (direction == "left") ? kPlaceRegion : kPickRegion;
  }

  static const auto& targetSlotsForDirection(const std::string& direction)
  {
    return (direction == "left") ? kPlaceSlots : kPickSlots;
  }

  void triggerCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    const Command command = parseCommand(msg->data);
    RCLCPP_INFO(LOGGER,
                "Commande recue: raw='%s' -> shape='%s', color='%s', direction='%s'",
                msg->data.c_str(), command.shape.c_str(), command.color.c_str(), command.direction.c_str());

    {
      std::lock_guard<std::mutex> lock(busy_mutex_);
      if (busy_) {
        RCLCPP_WARN(LOGGER, "Une tache pick&place est deja en cours, commande ignoree.");
        return;
      }
      busy_ = true;
    }

    std::thread([this, command]() {
      try {
        runPickPlace(command);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(LOGGER, "Erreur non geree dans runPickPlace: %s", e.what());
        publishStatus("failed");
      }

      std::lock_guard<std::mutex> lock(busy_mutex_);
      busy_ = false;
    }).detach();
  }

  void runPickPlace(const Command& command)
  {
    moveit::planning_interface::PlanningSceneInterface psi;
    std::map<std::string, moveit_msgs::msg::CollisionObject> objects;
    
    // Attendre que les objets apparaissent (Retry loop)
    for (int i = 0; i < 5; ++i) {
      objects = psi.getObjects();
      bool found = false;
      for (const auto& [id, object] : objects) {
        if (matchesRequest(id, command)) {
          found = true;
          break;
        }
      }
      if (found) break;
      RCLCPP_INFO(LOGGER, "Attente des objets dans la scene (tentative %d/5)...", i+1);
      rclcpp::sleep_for(std::chrono::milliseconds(500));
    }

    // Robust source filtering:
    // use the actual source table center from PlanningScene instead of hardcoded XY regions.
    // This keeps pick selection valid even if objects are reported in base_link or world.
    geometry_msgs::msg::Point source_table_center{};
    bool has_source_table_center = false;
    {
      const std::string source_table_id = (command.direction == "left") ? "table_pick_top" : "table_place_top";
      const auto it = objects.find(source_table_id);
      if (it != objects.end()) {
        source_table_center = objectCenterWorld(it->second);
        has_source_table_center = true;
      }
    }

    std::vector<std::string> candidates;
    std::vector<std::string> matching_pickables;
    RCLCPP_INFO(LOGGER, "Objets detectes dans la scene (%zu):", objects.size());
    for (const auto& [id, object] : objects) {
      const auto center = objectCenterWorld(object);
      bool pickable = isPickableObjectId(id);
      bool matches = matchesRequest(id, command);
      bool inside = false;
      if (has_source_table_center) {
        const double dx = center.x - source_table_center.x;
        const double dy = center.y - source_table_center.y;
        // table width is 0.18m in scene V8, object cluster is near center:
        // keep a relaxed radius to avoid frame/rounding issues.
        inside = std::hypot(dx, dy) <= 0.16;
      } else {
        // Fallback for older scenes where table IDs are unavailable.
        inside = isInsideRegion(center, sourceRegionForDirection(command.direction));
      }
      
      RCLCPP_INFO(LOGGER, "  - ID: %s | Pickable: %s | Matches: %s | Inside: %s | Pos: (%.2f, %.2f)", 
                  id.c_str(), pickable?"OUI":"NON", matches?"OUI":"NON", inside?"OUI":"NON", center.x, center.y);

      if (pickable && matches) {
        matching_pickables.push_back(id);
        if (inside) {
          candidates.push_back(id);
        }
      }
    }

    std::sort(matching_pickables.begin(), matching_pickables.end());
    if (candidates.empty() && !matching_pickables.empty()) {
      candidates = matching_pickables;
      RCLCPP_WARN(LOGGER,
                  "Aucun objet dans la region source detectee, fallback sur %zu objet(s) correspondant(s).",
                  candidates.size());
    }

    std::sort(candidates.begin(), candidates.end());

    if (candidates.empty()) {
      RCLCPP_ERROR(LOGGER, "Aucun objet source ne correspond a %s", command.shape.c_str());
      publishStatus("failed");
      return;
    }

    bool any_success = false;

    for (const auto& object_id : candidates) {
      const auto refreshed = psi.getObjects(std::vector<std::string>{ object_id });
      if (!refreshed.count(object_id)) continue;

      const auto& object = refreshed.at(object_id);
      const auto object_world = objectCenterWorld(object);

      publishStatus("plan");
      RCLCPP_INFO(LOGGER, "Planification MTC pour %s", object_id.c_str());

      int current_index = (command.direction == "left") ? placed_count_left_ : placed_count_right_;
      mtc_tutorial::MtcPlanningTask task;
      try {
        task = createTask(object_id, command.direction, object_world.z, current_index);
        // plan(n) = s'arreter des que n solutions *completes* (pipeline entier) sont trouvees.
        // plan(15) ne signifie pas "15 tentatives" : sans limite de temps, MTC continue apres la 1re
        // solution jusqu'a en avoir 15 -> execute() n'est jamais atteint et le bras ne bouge pas.
        if (task.planWithIkReassert(1, tcpInParentIsometryForIk(), last_grasp_ik_T_for_reassert_,
                                    tcpParentLinkForIk(), object_id)) {
          publishStatus("pick");
          task.introspection().publishSolution(*task.solutions().front());
          
          // CRUCIAL: MTC execute() declenche les actions sur /execute_task_solution
          auto result = task.execute(*task.solutions().front());

          if (result.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
            any_success = true;
            if (command.direction == "left") placed_count_left_++;
            else placed_count_right_++;
            
            publishStatus("place");
            RCLCPP_INFO(LOGGER, "Pick & Place reussi pour %s", object_id.c_str());
            
            // Attendre un peu que la scène MoveIt se mette à jour avant la prochaine itération
            std::this_thread::sleep_for(std::chrono::seconds(2));
          } else {
            RCLCPP_ERROR(LOGGER, "Echec de l'execution MTC pour %s", object_id.c_str());
          }
        } else {
          RCLCPP_ERROR(LOGGER, "Echec de la planification MTC pour %s", object_id.c_str());
        }
      } catch (const mtc::InitStageException& e) {
        RCLCPP_ERROR_STREAM(LOGGER, e);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(LOGGER, "MTC abandon: %s", e.what());
      }

      rclcpp::sleep_for(std::chrono::milliseconds(500));
    }

    publishStatus(any_success ? "success" : "failed");
  }

  bool refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model) {
    if (tcp_tool_frame_required_ && tcp_tool_frame_.empty()) {
      RCLCPP_ERROR(LOGGER,
                   "tcp_tool_frame_required:=true mais tcp_tool_frame est vide — definir le lien TCP URDF.");
      tcp_cache_ready_ = false;
      return false;
    }
    const std::string tool = mtc_tutorial::resolveTcpToolFrame(tcp_tool_frame_, kHandFrame);
    std::string ik_tip_link = kHandFrame;
    if (const moveit::core::JointModelGroup* arm_jmg = model->getJointModelGroup(kArmGroup)) {
      if (const kinematics::KinematicsBaseConstPtr& sol = arm_jmg->getSolverInstance()) {
        if (!sol->getTipFrames().empty()) {
          ik_tip_link = sol->getTipFrames().front();
          if (!ik_tip_link.empty() && ik_tip_link[0] == '/') {
            ik_tip_link = ik_tip_link.substr(1);
          }
        }
      } else {
        RCLCPP_WARN(LOGGER, "Pas de solveur IK pour le groupe '%s' — fallback kHandFrame.", kArmGroup);
      }
    }
    if (model->hasEndEffector(kHandGroup)) {
      const moveit::core::JointModelGroup* eef_jmg = model->getEndEffector(kHandGroup);
      if (eef_jmg && eef_jmg->isEndEffector()) {
        const std::string srdf_tip = eef_jmg->getEndEffectorParentGroup().second;
        if (srdf_tip != ik_tip_link) {
          RCLCPP_WARN(LOGGER, "SRDF EEF parent_link '%s' != tip solveur arm '%s' — utilisation du solveur.",
                      srdf_tip.c_str(), ik_tip_link.c_str());
        }
      }
    }
    const auto r = mtc_tutorial::getTcpTransformForIkTipFrameFromDefaultState(model, tool, ik_tip_link);
    if (!r.ok) {
      RCLCPP_ERROR(LOGGER, "getTcpTransformForIkTipFrameFromDefaultState('%s', tip='%s'): %s", tool.c_str(),
                   ik_tip_link.c_str(), r.error.c_str());
      tcp_cache_ready_ = false;
      return false;
    }
    std::string w;
    if (tcp_warn_nonfixed_ && !mtc_tutorial::tcpParentJointIsFixed(model, tool, &w)) {
      RCLCPP_WARN(LOGGER, "TCP '%s': %s — parent→TCP = FK à l’état défaut SRDF.", tool.c_str(), w.c_str());
    }
    tcp_parent_link_ = ik_tip_link;
    tcp_parent_T_tcp_ = r.parent_T_tcp;
    tcp_cache_ready_ = true;
    if (!tcp_logged_once_) {
      tcp_logged_once_ = true;
      const Eigen::AngleAxisd aa(r.parent_T_tcp.linear());
      RCLCPP_INFO(LOGGER,
                  "TCP (URDF): tool=%s parent=%s t=(%.6f,%.6f,%.6f) rot_angle=%.6f rad",
                  tool.c_str(), tcp_parent_link_.c_str(), r.parent_T_tcp.translation().x(),
                  r.parent_T_tcp.translation().y(), r.parent_T_tcp.translation().z(), aa.angle());
    }
    return true;
  }

  Eigen::Isometry3d tcpInParentIsometryForIk() {
    if (!tcp_cache_ready_) {
      throw std::logic_error("tcpInParentIsometryForIk: cache TCP invalide.");
    }
    return tcp_parent_T_tcp_;
  }

  std::string tcpParentLinkForIk() const {
    if (!tcp_cache_ready_) {
      throw std::logic_error("tcpParentLinkForIk: cache TCP invalide.");
    }
    return tcp_parent_link_;
  }

  mtc_tutorial::MtcPlanningTask createTask(const std::string& object_id,
                                           const std::string& direction,
                                           double object_center_z,
                                           int place_index)
  {
    mtc_tutorial::MtcPlanningTask task;
    task.stages()->setName("pick_place_" + object_id);
    task.loadRobotModel(shared_from_this());
    if (!refreshTcpFromModel(task.getRobotModel())) {
      throw std::runtime_error(
          "TCP: FK depuis robot_description impossible — tcp_tool_frame / eef / URDF.");
    }

    task.setProperty("group", kArmGroup);
    task.setProperty("eef", kHandGroup);

    auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
    sampling_planner->setPlannerId("RRTConnectkConfigDefault");
    sampling_planner->setTimeout(4.0);

    auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    // Accélération de la vitesse de mouvement global pour exécuter rapidement
    cartesian_planner->setMaxVelocityScalingFactor(1.0);
    cartesian_planner->setMaxAccelerationScalingFactor(1.0);
    // Use finer interpolation to avoid "trajectory too short" failures.
    cartesian_planner->setStepSize(0.0005);
    cartesian_planner->setJumpThreshold(0.0);

    const std::vector<std::string> grasp_contact_links{ "gripper_left", "gripper_right", kHandFrame };
    // link_6 : géométrie poignet vs table (ACM) ; kHandFrame : TCP — pas comme tip_link MoveIt.
    const std::vector<std::string> robot_links_vs_tables{
        "base_link", "link_1", "link_2", "link_3", "link_4", "link_5", "link_6", kHandFrame,
        "gripper_left", "gripper_right",
    };
    mtc::Stage* current_state_ptr = nullptr;
    {
      auto stage = std::make_unique<mtc::stages::CurrentState>("current state");
      current_state_ptr = stage.get();
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
      stage->setGroup(kHandGroup);
      stage->setGoal("open");
      task.add(std::move(stage));
    }

    // Collisions bras / tables (objets monde): assouplissement dans le conteneur "pick object"
    // via ModifyPlanningScene *avant* grasp IK (voir moveit2_tutorials pick_and_place MTC).

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow connect ACM (move to pick)");
      appendConnectAcmPickApproach(stage.get(), robot_links_vs_tables);
      task.add(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::Connect>(
          "move to pick",
          mtc::stages::Connect::GroupPlannerVector{ { kArmGroup, sampling_planner } });
      stage->setTimeout(12.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    mtc::Stage* attach_object_stage = nullptr;

    {
      auto grasp = std::make_unique<mtc::SerialContainer>("pick object");
      task.properties().exposeTo(grasp->properties(), { "eef", "group" });
      grasp->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });

      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", kHandFrame);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(kGraspApproachMin, kGraspApproachMax);

        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = kWorldFrame; // Approche du DESSUS (axe Z negatif)
        vec.vector.z = -1.0; 
        stage->setDirection(vec);

        grasp->insert(std::move(stage));
      }

      // Avant GenerateGraspPose + ComputeIK : autoriser main / avant-bras / objet vs plateau
      // (sinon IK echoue avec "eef in collision: gripper_left - table_pick_top").
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
            "allow collision (reach grasp)");
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(std::string(tbl), true);
          for (const auto& link : robot_links_vs_tables) {
            stage->allowCollisions(link, tbl, true);
          }
        }
        stage->allowCollisions(object_id, grasp_contact_links, true);
        stage->allowCollisions("gripper_left", "gripper_right", true);
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(object_id, tbl, true);
        }
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose("open");
        stage->setObject(object_id);  // CRITIQUE : definit l'objet a saisir
        stage->setMonitoredStage(current_state_ptr);
        stage->setAngleDelta(3.14159265358979323846 / 16.0); // 11.25deg = 32 poses!

        const Eigen::Isometry3d tcp_in_gripper = tcpInParentIsometryForIk();
        Eigen::Isometry3d tool_tune = Eigen::Isometry3d::Identity();
        const Eigen::Quaterniond q_tune =
            Eigen::AngleAxisd(grasp_ik_tool_tune_yaw_, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(grasp_ik_tool_tune_pitch_, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(grasp_ik_tool_tune_roll_, Eigen::Vector3d::UnitX());
        tool_tune.linear() = q_tune.toRotationMatrix();
        tool_tune.translation().z() = grasp_ik_tool_tune_z_;

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(48); // Keep search broad but bounded
        wrapper->setMinSolutionDistance(0.01);
        // MTC ComputeIK teste la pose outil AVANT l'IK avec isTargetPoseCollidingInEEF (compute_ik.cpp).
        // allowCollisions() sur la scene ne desactive pas ce test — il faut ignore_collisions=true pour
        // tolerer le doigt sur le plateau (table_pick_top), puis Connect/OMPL valident le chemin reel.
        wrapper->setIgnoreCollisions(true);
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        last_grasp_ik_T_for_reassert_ = tcp_in_gripper * tool_tune;
        wrapper->setIKFrame(last_grasp_ik_T_for_reassert_, tcpParentLinkForIk());

        grasp->insert(std::move(wrapper));
      }

      // MoveTo("close") valide l'etat de depart : a la pose de prehension les doigts peuvent
      // penetrer legerement le CollisionObject — repousser les memes ACM que pour le reach.
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
            "allow collision (close grasp)");
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(std::string(tbl), true);
          for (const auto& link : robot_links_vs_tables) {
            stage->allowCollisions(link, tbl, true);
          }
        }
        stage->allowCollisions(object_id, grasp_contact_links, true);
        stage->allowCollisions("gripper_left", "gripper_right", true);
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(object_id, tbl, true);
        }
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
        stage->setGroup(kHandGroup);
        stage->setGoal("close");
        grasp->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach object");
        stage->attachObject(object_id, kHandFrame);
        attach_object_stage = stage.get();
        grasp->insert(std::move(stage));
      }

      {
        // LIFT: le bras doit soulever l'objet. On autorise les collisions avec la table
        // car le coude peut effleurer le plateau pendant le decollage.
        auto stage = std::make_unique<mtc::stages::MoveRelative>("lift object", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(kLiftMin, kLiftMax);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
        stage->properties().set("marker_ns", "lift_object");

        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = kWorldFrame;
        vec.vector.z = 1.0;
        stage->setDirection(vec);

        grasp->insert(std::move(stage));
      }

      task.add(std::move(grasp));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow connect ACM (move to place)");
      appendConnectAcmPlaceTransit(stage.get(), robot_links_vs_tables);
      task.add(std::move(stage));
    }

    {
      // move to place: augmenter le timeout car le bras doit balayer de Y+0.22 a Y-0.22
      // (44cm de mouvement lateral) — le planificateur a besoin de temps
      auto stage = std::make_unique<mtc::stages::Connect>(
          "move to place",
          mtc::stages::Connect::GroupPlannerVector{ { kArmGroup, sampling_planner } });
      stage->setTimeout(15.0);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task.add(std::move(stage));
    }

    {
      auto place = std::make_unique<mtc::SerialContainer>("place object");
      task.properties().exposeTo(place->properties(), { "eef", "group" });
      place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
            "allow collision (place reach)");
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(std::string(tbl), true);
          for (const auto& link : robot_links_vs_tables) {
            stage->allowCollisions(link, tbl, true);
          }
        }
        stage->allowCollisions(object_id, grasp_contact_links, true);
        stage->allowCollisions("gripper_left", "gripper_right", true);
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(object_id, tbl, true);
        }
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->properties().set("marker_ns", "place_pose");
        stage->setObject(object_id);

        geometry_msgs::msg::PoseStamped target_pose_msg;
        target_pose_msg.header.frame_id = kWorldFrame;
        target_pose_msg.pose.orientation.w = 1.0;
        target_pose_msg.pose.position.x = kPlaceCenterX;

        // Décallage dynamique de 8 cm pour éviter les collisions entre les objets
        double offset_y = place_index * 0.08;
        target_pose_msg.pose.position.y =
            (direction == "left") ? (kPlaceCenterY - kPlaceLaneOffset - offset_y)
                                  : (kPlaceCenterY + kPlaceLaneOffset + offset_y);
        
        // Relever legerement la pose cible pour eviter l'echec IK au ras de la table.
        target_pose_msg.pose.position.z = object_center_z + 0.025;
        stage->setPose(target_pose_msg);
        stage->setMonitoredStage(attach_object_stage);

        auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(32);
        wrapper->setMinSolutionDistance(0.0);
        wrapper->setIgnoreCollisions(true);
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
        wrapper->setIKFrame(object_id);

        place->insert(std::move(wrapper));
      }

      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
        stage->setGroup(kHandGroup);
        stage->setGoal("open");
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
        stage->detachObject(object_id, kHandFrame);
        place->insert(std::move(stage));
      }

      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow retreat collisions");
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(std::string(tbl), true);
          for (const auto& link : robot_links_vs_tables) {
            stage->allowCollisions(link, tbl, true);
          }
        }
        for (const char* tbl : kSceneTableCollisionIds) {
          stage->allowCollisions(object_id, tbl, true);
        }
        place->insert(std::move(stage));
      }

      {
        // RETRAIT: monter vers le haut apres depot
        auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
        stage->setMinMaxDistance(kRetreatMin, kRetreatMax);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
        stage->properties().set("marker_ns", "retreat");

        geometry_msgs::msg::Vector3Stamped vec;
        vec.header.frame_id = kWorldFrame;
        vec.vector.z = 1.0;  // Monter: evite la table de depot
        stage->setDirection(vec);

        place->insert(std::move(stage));
      }

      task.add(std::move(place));
    }

    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("return home", sampling_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setGroup(kArmGroup);
      stage->setGoal("home");
      task.add(std::move(stage));
    }

    return task;
  }

  void publishStatus(const std::string& status) const
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
  }

  std::string tcp_tool_frame_;
  double grasp_ik_tool_tune_roll_{ 0.0 };
  double grasp_ik_tool_tune_pitch_{ 0.0 };
  double grasp_ik_tool_tune_yaw_{ 0.0 };
  double grasp_ik_tool_tune_z_{ 0.0 };
  bool tcp_tool_frame_required_{ false };
  bool tcp_warn_nonfixed_{ true };
  std::string tcp_parent_link_;
  Eigen::Isometry3d tcp_parent_T_tcp_{ Eigen::Isometry3d::Identity() };
  Eigen::Isometry3d last_grasp_ik_T_for_reassert_{ Eigen::Isometry3d::Identity() };
  bool tcp_cache_ready_{ false };
  bool tcp_logged_once_{ false };

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trigger_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr arm_traj_pub_;
  rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_client_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  rclcpp::TimerBase::SharedPtr auto_timer_;  // Timer one-shot pour auto_command

  mutable std::mutex joint_state_mutex_;
  sensor_msgs::msg::JointState latest_joint_state_;

  mutable std::mutex busy_mutex_;
  bool busy_{ false };
  int placed_count_left_{ 0 };
  int placed_count_right_{ 0 };
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<MTCTaskNode>(options);
  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
