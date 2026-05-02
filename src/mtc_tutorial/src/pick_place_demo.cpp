/**
 * ╔══════════════════════════════════════════════════════════════════════════╗
 * ║         PICK & PLACE — MoveIt Task Constructor (MTC)                   ║
 * ║         Antigravity AI — Bras Robotique ROS2/MoveIt2                   ║
 * ╚══════════════════════════════════════════════════════════════════════════╝
 *
 *  PIPELINE COMPLET :
 *  CurrentState → OpenGripper (groupe gripper) → Connect(arm OMPL) → [PICK] →
 *  Connect → [PLACE] → ReturnHome + open gripper
 *
 *  Chaque container utilise :
 *    • CartesianPath   → approche/retrait/saisie (linéaire en XYZ)
 *    • PipelinePlanner → mouvements libres (OMPL/RRTConnect)
 *    • IK implicite    → résolution q = IK(T_grasp) dans GenerateGraspPose
 */

// ── ROS2 ──────────────────────────────────────────────────────────────────
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <rclcpp/rclcpp.hpp>

// ── MoveIt2 Core ──────────────────────────────────────────────────────────
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>

// ── Geometry ──────────────────────────────────────────────────────────────
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/robot_model/robot_model.h>
#include "mtc_tutorial/mtc_ik_reinit.hpp"
#include "mtc_tutorial/tcp_ik_frame.hpp"

// ── Messages ──────────────────────────────────────────────────────────────
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

namespace mtc = moveit::task_constructor;

// ═══════════════════════════════════════════════════════════════════════════
//  ⚙️  CONFIGURATION — ADAPTER À TON BRAS ROBOTIQUE
// ═══════════════════════════════════════════════════════════════════════════
struct RobotConfig {
  // Groupes de planification (noms dans ton SRDF)
  std::string arm_group          = "arm";
  std::string gripper_group      = "gripper";
  std::string finger_right_group = "finger_right";
  // Poses nommées (noms dans ton SRDF)
  std::string arm_home_pose      = "home";
  std::string gripper_open_pose  = "open";
  std::string gripper_close_pose = "close";
  /// Objectifs joint_7 pour MoveTo sur le groupe « arm » (évite overlapping joints avec Connect).
  double gripper_open_joint_value  = 0.02;
  double gripper_close_joint_value = 0.006;
  // Frames TF
  std::string base_frame         = "base_link";
  std::string eef_link           = "grasp_frame";
  std::string attach_link        = "attach_frame";
  std::string hand_frame         = "grasp_frame";
  // Géométrie du pick & place
  double approach_distance       = 0.10;   // [m] distance d'approche verticale
  double lift_distance           = 0.15;   // [m] hauteur de soulèvement
  double retreat_distance        = 0.10;   // [m] distance de retrait après dépôt
  // Pose de l'objet cible (à adapter selon ta scène)
  double object_x                = 0.30;
  double object_y                = 0.00;
  double object_z                = 0.05;
  // Pose de dépôt
  double place_x                 = 0.30;
  double place_y                 = 0.25;
  double place_z                 = 0.10;
  // Scaling vitesse/accélération [0-1]
  double velocity_scaling        = 0.5;
  double accel_scaling           = 0.5;
  // IK
  double ik_timeout              = 0.005;  // [s]
  int    ik_attempts             = 8;
  // OMPL
  double planning_time           = 5.0;    // [s]
  int    planning_attempts       = 5;
  // Nombre de solutions à générer par stage
  int    max_solutions           = 8;
  // TCP : lu depuis l’URDF via MoveIt (lien vide = eef_link)
  std::string tcp_tool_frame               = "";
  bool        tcp_warn_if_joint_not_fixed = true;
  bool        tcp_tool_frame_required     = false;
};

// ═══════════════════════════════════════════════════════════════════════════
//  CLASSE PRINCIPALE
// ═══════════════════════════════════════════════════════════════════════════
class PickPlaceNode
{
public:
  PickPlaceNode(const rclcpp::NodeOptions& options)
  : node_(std::make_shared<rclcpp::Node>("pick_place_node", options))
  {
    // Déclarer les paramètres ROS2 (overridables depuis le launch file)
    node_->declare_parameter("arm_group",          cfg_.arm_group);
    node_->declare_parameter("gripper_group",      cfg_.gripper_group);
    node_->declare_parameter("finger_right_group", cfg_.finger_right_group);
    node_->declare_parameter("arm_home_pose",      cfg_.arm_home_pose);
    node_->declare_parameter("gripper_open_pose",  cfg_.gripper_open_pose);
    node_->declare_parameter("gripper_close_pose", cfg_.gripper_close_pose);
    node_->declare_parameter("gripper_open_joint_value", cfg_.gripper_open_joint_value);
    node_->declare_parameter("gripper_close_joint_value", cfg_.gripper_close_joint_value);
    node_->declare_parameter("base_frame",         cfg_.base_frame);
    node_->declare_parameter("eef_link",           cfg_.eef_link);
    node_->declare_parameter("attach_link",       cfg_.attach_link);
    node_->declare_parameter("approach_distance",  cfg_.approach_distance);
    node_->declare_parameter("lift_distance",      cfg_.lift_distance);
    node_->declare_parameter("retreat_distance",   cfg_.retreat_distance);
    node_->declare_parameter("object_x",           cfg_.object_x);
    node_->declare_parameter("object_y",           cfg_.object_y);
    node_->declare_parameter("object_z",           cfg_.object_z);
    node_->declare_parameter("place_x",            cfg_.place_x);
    node_->declare_parameter("place_y",            cfg_.place_y);
    node_->declare_parameter("place_z",            cfg_.place_z);
    node_->declare_parameter("velocity_scaling",   cfg_.velocity_scaling);
    node_->declare_parameter("planning_time",      cfg_.planning_time);
    node_->declare_parameter("tcp_tool_frame", cfg_.tcp_tool_frame);
    node_->declare_parameter("tcp_warn_if_joint_not_fixed", cfg_.tcp_warn_if_joint_not_fixed);
    node_->declare_parameter("tcp_tool_frame_required", cfg_.tcp_tool_frame_required);

    // Lire les paramètres
    cfg_.arm_group          = node_->get_parameter("arm_group").as_string();
    cfg_.gripper_group      = node_->get_parameter("gripper_group").as_string();
    cfg_.finger_right_group = node_->get_parameter("finger_right_group").as_string();
    cfg_.arm_home_pose      = node_->get_parameter("arm_home_pose").as_string();
    cfg_.gripper_open_pose  = node_->get_parameter("gripper_open_pose").as_string();
    cfg_.gripper_close_pose = node_->get_parameter("gripper_close_pose").as_string();
    cfg_.gripper_open_joint_value  = node_->get_parameter("gripper_open_joint_value").as_double();
    cfg_.gripper_close_joint_value = node_->get_parameter("gripper_close_joint_value").as_double();
    cfg_.base_frame         = node_->get_parameter("base_frame").as_string();
    cfg_.eef_link           = node_->get_parameter("eef_link").as_string();
    cfg_.attach_link        = node_->get_parameter("attach_link").as_string();
    cfg_.approach_distance  = node_->get_parameter("approach_distance").as_double();
    cfg_.lift_distance      = node_->get_parameter("lift_distance").as_double();
    cfg_.retreat_distance   = node_->get_parameter("retreat_distance").as_double();
    cfg_.object_x           = node_->get_parameter("object_x").as_double();
    cfg_.object_y           = node_->get_parameter("object_y").as_double();
    cfg_.object_z           = node_->get_parameter("object_z").as_double();
    cfg_.place_x            = node_->get_parameter("place_x").as_double();
    cfg_.place_y            = node_->get_parameter("place_y").as_double();
    cfg_.place_z            = node_->get_parameter("place_z").as_double();
    cfg_.velocity_scaling   = node_->get_parameter("velocity_scaling").as_double();
    cfg_.planning_time      = node_->get_parameter("planning_time").as_double();
    cfg_.tcp_tool_frame     = node_->get_parameter("tcp_tool_frame").as_string();
    cfg_.tcp_warn_if_joint_not_fixed = node_->get_parameter("tcp_warn_if_joint_not_fixed").as_bool();
    cfg_.tcp_tool_frame_required = node_->get_parameter("tcp_tool_frame_required").as_bool();

    RCLCPP_INFO(node_->get_logger(),
      "[Config] arm=%s | gripper=%s | eef=%s | tcp_tool_frame='%s'",
      cfg_.arm_group.c_str(), cfg_.gripper_group.c_str(), cfg_.eef_link.c_str(), cfg_.tcp_tool_frame.c_str());
  }

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface()
  { return node_->get_node_base_interface(); }

  // ──────────────────────────────────────────────────────────────────────
  //  ÉTAPE 1 : Ajouter les objets dans la Planning Scene
  // ──────────────────────────────────────────────────────────────────────
  void setupScene()
  {
    moveit::planning_interface::PlanningSceneInterface psi;
    std::vector<moveit_msgs::msg::CollisionObject> objects;

    // ── Objet à saisir ──────────────────────────────────────────────────
    {
      moveit_msgs::msg::CollisionObject obj;
      obj.id = "object";
      obj.header.frame_id = cfg_.base_frame;
      obj.header.stamp = node_->now();

      shape_msgs::msg::SolidPrimitive prim;
      prim.type = prim.CYLINDER;
      prim.dimensions = {0.10, 0.025};  // hauteur=10cm, rayon=2.5cm

      geometry_msgs::msg::Pose pose;
      pose.position.x    = cfg_.object_x;
      pose.position.y    = cfg_.object_y;
      pose.position.z    = cfg_.object_z;
      pose.orientation.w = 1.0;

      obj.primitives.push_back(prim);
      obj.primitive_poses.push_back(pose);
      obj.operation = obj.ADD;
      objects.push_back(obj);
    }

    // ── Table de travail ─────────────────────────────────────────────────
    {
      moveit_msgs::msg::CollisionObject table;
      table.id = "table";
      table.header.frame_id = cfg_.base_frame;
      table.header.stamp = node_->now();

      shape_msgs::msg::SolidPrimitive prim;
      prim.type = prim.BOX;
      prim.dimensions = {0.80, 0.80, 0.03};  // 80x80cm, épaisseur 3cm

      geometry_msgs::msg::Pose pose;
      pose.position.x    = 0.40;
      pose.position.y    = 0.00;
      pose.position.z    = -0.015;
      pose.orientation.w = 1.0;

      table.primitives.push_back(prim);
      table.primitive_poses.push_back(pose);
      table.operation = table.ADD;
      objects.push_back(table);
    }

    // ── Zone de dépôt ─────────────────────────────────────────────────
    {
      moveit_msgs::msg::CollisionObject target;
      target.id = "target_location";
      target.header.frame_id = cfg_.base_frame;
      target.header.stamp = node_->now();

      shape_msgs::msg::SolidPrimitive prim;
      prim.type = prim.BOX;
      prim.dimensions = {0.12, 0.12, 0.02};

      geometry_msgs::msg::Pose pose;
      pose.position.x    = cfg_.place_x;
      pose.position.y    = cfg_.place_y;
      pose.position.z    = 0.01;
      pose.orientation.w = 1.0;

      target.primitives.push_back(prim);
      target.primitive_poses.push_back(pose);
      target.operation = target.ADD;
      objects.push_back(target);
    }

    psi.applyCollisionObjects(objects);
    RCLCPP_INFO(node_->get_logger(),
      "[Scene] ✓ object + table + target_location ajoutés");

    // Pause pour laisser le temps à la scene d'être publiée
    rclcpp::sleep_for(std::chrono::milliseconds(500));
  }

  // ──────────────────────────────────────────────────────────────────────
  //  ÉTAPE 2 : Construire la Task MTC
  // ──────────────────────────────────────────────────────────────────────
  bool buildTask()
  {
    // ─── Création de la Task ─────────────────────────────────────────
    task_ = std::make_unique<mtc_tutorial::MtcPlanningTask>();
    task_->stages()->setName("pick_place_pipeline");
    task_->loadRobotModel(node_);
    if (!refreshTcpFromModel(task_->getRobotModel())) {
      return false;
    }

    // Propriétés globales de la task (héritées par tous les stages)
    task_->setProperty("group",     cfg_.arm_group);
    task_->setProperty("eef",       cfg_.gripper_group);
    task_->setProperty("object", std::string("object"));

    // ─── SOLVEURS ─────────────────────────────────────────────────────

    // 1. CartesianPath : trajectoires linéaires cartésiennes
    auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian->setMaxVelocityScalingFactor(cfg_.velocity_scaling);
    cartesian->setMaxAccelerationScalingFactor(cfg_.accel_scaling);
    cartesian->setStepSize(0.005);
    cartesian->setJumpThreshold(0.0);

    // 2. PipelinePlanner (OMPL) : planification libre dans C-space
    auto ompl = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
    ompl->setMaxVelocityScalingFactor(cfg_.velocity_scaling);
    ompl->setMaxAccelerationScalingFactor(cfg_.accel_scaling);
    ompl->setProperty("goal_joint_tolerance", 1e-5);
    ompl->setProperty("goal_position_tolerance", 1e-4);
    ompl->setProperty("goal_orientation_tolerance", 1e-4);

    // 3. Joint Interpolation : ouverture/fermeture pince (sans collision)
    auto joint_interp = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
    joint_interp->setMaxVelocityScalingFactor(cfg_.velocity_scaling);

    mtc::Stage* current_state_ptr = nullptr;
    mtc::Stage* attach_object_stage = nullptr;

    // ─── STAGE 0 : CurrentState ───────────────────────────────────────
    // Capture l'état articulaire courant comme point de départ
    {
      auto stage = std::make_unique<mtc::stages::CurrentState>("current_state");
      current_state_ptr = stage.get();
      task_->add(std::move(stage));
    }

    // ─── STAGE 1 : Ouvrir la pince (groupe gripper : joint_7 gauche + droite) ──
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open_gripper", joint_interp);
      stage->setGroup(cfg_.gripper_group);
      stage->setGoal(cfg_.gripper_open_pose);
      task_->add(std::move(stage));
    }

    // ─── STAGE 2 : Connect home → pre-grasp (OMPL) ────────────────────
    {
      mtc::stages::Connect::GroupPlannerVector planners = {
        {cfg_.arm_group, ompl},
      };
      auto stage = std::make_unique<mtc::stages::Connect>(
        "connect_home_to_pick", planners);
      stage->setTimeout(cfg_.planning_time);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task_->add(std::move(stage));
    }

    // ══════════════════════════════════════════════════════════════════
    //  PICK CONTAINER  (SerialContainer)
    //  Séquence : Approche → IK→Grasp → AllowCollision → CloseGripper → Lift
    // ══════════════════════════════════════════════════════════════════
    {
      auto pick = std::make_unique<mtc::SerialContainer>("pick_object");
      task_->properties().exposeTo(pick->properties(),
        {"eef", "group", "object"});
      pick->properties().configureInitFrom(mtc::Stage::PARENT,
        {"eef", "group", "object"});

      // ── PICK 1 : Approche de l'objet (CartesianPath, -Z) ────────────
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "approach_object", cartesian);
        stage->properties().set("marker_ns", "approach");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        stage->setMinMaxDistance(cfg_.approach_distance * 0.5,
                                 cfg_.approach_distance);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());

        // Direction : descendre en Z (repère de l'EEF)
        geometry_msgs::msg::TwistStamped dir;
        dir.header.frame_id = cfg_.eef_link;
        dir.twist.linear.z  = -1.0;  // -Z = vers l'objet
        stage->setDirection(dir);
        pick->insert(std::move(stage));
      }

      // ── PICK 2 : Générer les poses de saisie + résoudre IK ──────────
      // GenerateGraspPose crée N poses autour de l'objet (angles/delta_z)
      // et résout l'IK pour chacune → selectionne les faisables
      {
        auto stage = std::make_unique<mtc::stages::GenerateGraspPose>(
          "generate_grasp_pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->setPreGraspPose(cfg_.gripper_open_pose);
        stage->setObject("object");
        stage->setAngleDelta(M_PI / 12.0);  // résolution angulaire (15°)
        stage->setMonitoredStage(current_state_ptr);

        // IK : résoudre q = IK(T_grasp) pour chaque pose générée
        auto wrapper =
          std::make_unique<mtc::stages::ComputeIK>("grasp_ik", std::move(stage));
        wrapper->setMaxIKSolutions(cfg_.max_solutions);
        wrapper->setMinSolutionDistance(1.0);   // distance min entre solutions [rad]
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT,
          {"eef", "group", "object"});
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        wrapper->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
        wrapper->properties().set("marker_ns", "grasp_ik");
        pick->insert(std::move(wrapper));
      }

      // ── PICK 3 : AllowCollision objet ↔ pince ────────────────────────
      // Sans ça, la fermeture de la pince génère une collision
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow_collision_object_gripper");
        stage->allowCollisions("object",
          task_->getRobotModel()
            ->getJointModelGroup(cfg_.gripper_group)
            ->getLinkModelNamesWithCollisionGeometry(),
          true);  // true = autoriser
        pick->insert(std::move(stage));
      }

      // ── PICK 4 : Fermer la pince ────────────────────────────────────
      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("close_gripper", joint_interp);
        stage->setGroup(cfg_.gripper_group);
        stage->setGoal(cfg_.gripper_close_pose);
        pick->insert(std::move(stage));
      }

      // ── PICK 5 : Attacher l'objet au robot ──────────────────────────
      // L'objet devient solidaire du robot dans la PlanningScene
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "attach_object");
        stage->attachObject("object", cfg_.attach_link);
        attach_object_stage = stage.get();
        pick->insert(std::move(stage));
      }

      // ── PICK 6 : Soulever l'objet (CartesianPath, +Z base_link) ─────
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "lift_object", cartesian);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        stage->setMinMaxDistance(cfg_.lift_distance * 0.6,
                                 cfg_.lift_distance);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
        stage->properties().set("marker_ns", "lift");

        // Direction : monter en Z (repère world/base)
        geometry_msgs::msg::TwistStamped dir;
        dir.header.frame_id = cfg_.base_frame;
        dir.twist.linear.z  = +1.0;  // +Z = vers le haut
        stage->setDirection(dir);
        pick->insert(std::move(stage));
      }

      task_->add(std::move(pick));
    }
    // ══════════════════════════════════════════════════════════════════
    //  STAGE 3 : Connect pick → pre-place (OMPL)
    // ══════════════════════════════════════════════════════════════════
    {
      mtc::stages::Connect::GroupPlannerVector planners = {
        {cfg_.arm_group, ompl},
      };
      auto stage = std::make_unique<mtc::stages::Connect>(
        "connect_pick_to_place", planners);
      stage->setTimeout(cfg_.planning_time);
      stage->properties().configureInitFrom(mtc::Stage::PARENT);
      task_->add(std::move(stage));
    }

    // ══════════════════════════════════════════════════════════════════
    //  PLACE CONTAINER  (SerialContainer)
    //  Séquence : LowerObject → IK→PlacePose → OpenGripper →
    //             ForbidCollision → DetachObject → Retreat
    // ══════════════════════════════════════════════════════════════════
    {
      auto place = std::make_unique<mtc::SerialContainer>("place_object");
      task_->properties().exposeTo(place->properties(),
        {"eef", "group", "object"});
      place->properties().configureInitFrom(mtc::Stage::PARENT,
        {"eef", "group", "object"});

      // ── PLACE 1 : Descendre vers la zone de dépôt ───────────────────
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "lower_object", cartesian);
        stage->properties().set("marker_ns", "lower");
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        stage->setMinMaxDistance(cfg_.approach_distance * 0.5,
                                 cfg_.approach_distance);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());

        geometry_msgs::msg::TwistStamped dir;
        dir.header.frame_id = cfg_.base_frame;
        dir.twist.linear.z  = -1.0;  // descendre
        stage->setDirection(dir);
        place->insert(std::move(stage));
      }

      // ── PLACE 2 : Générer pose de dépôt + IK ───────────────────────
      {
        // Pose cible de dépôt
        geometry_msgs::msg::PoseStamped place_pose;
        place_pose.header.frame_id = cfg_.base_frame;
        place_pose.pose.position.x  = cfg_.place_x;
        place_pose.pose.position.y  = cfg_.place_y;
        place_pose.pose.position.z  = cfg_.place_z;
        place_pose.pose.orientation.w = 1.0;

        auto stage = std::make_unique<mtc::stages::GeneratePlacePose>(
          "generate_place_pose");
        stage->properties().configureInitFrom(mtc::Stage::PARENT);
        stage->setObject("object");
        stage->setPose(place_pose);
        stage->setMonitoredStage(attach_object_stage);

        // Résoudre l'IK pour la pose de dépôt
        auto wrapper = std::make_unique<mtc::stages::ComputeIK>(
          "place_ik", std::move(stage));
        wrapper->setMaxIKSolutions(cfg_.max_solutions);
        // Place : la cible interface est l'objet attaché (repère objet), pas le TCP outil.
        wrapper->properties().configureInitFrom(mtc::Stage::PARENT,
          {"eef", "group", "object"});
        wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, {"target_pose"});
        wrapper->setIKFrame("object");
        wrapper->properties().set("marker_ns", "place_ik");
        place->insert(std::move(wrapper));
      }

      // ── PLACE 3 : Ouvrir la pince ───────────────────────────────────
      {
        auto stage = std::make_unique<mtc::stages::MoveTo>("open_gripper_place", joint_interp);
        stage->setGroup(cfg_.gripper_group);
        stage->setGoal(cfg_.gripper_open_pose);
        place->insert(std::move(stage));
      }

      // ── PLACE 4 : Interdire collision objet ↔ pince ─────────────────
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "forbid_collision_object_gripper");
        stage->allowCollisions("object",
          task_->getRobotModel()
            ->getJointModelGroup(cfg_.gripper_group)
            ->getLinkModelNamesWithCollisionGeometry(),
          false);  // false = interdire à nouveau
        place->insert(std::move(stage));
      }

      // ── PLACE 5 : Détacher l'objet ──────────────────────────────────
      {
        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "detach_object");
        stage->detachObject("object", cfg_.attach_link);
        place->insert(std::move(stage));
      }

      // ── PLACE 6 : Retrait de la zone de dépôt ───────────────────────
      {
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
          "retreat_from_place", cartesian);
        stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
        stage->setMinMaxDistance(cfg_.retreat_distance * 0.5,
                                 cfg_.retreat_distance);
        stage->setIKFrame(tcpInParentIsometryForIk(), tcpParentLinkForIk());
        stage->properties().set("marker_ns", "retreat");

        geometry_msgs::msg::TwistStamped dir;
        dir.header.frame_id = cfg_.base_frame;
        dir.twist.linear.z  = +1.0;  // monter
        stage->setDirection(dir);
        place->insert(std::move(stage));
      }

      task_->add(std::move(place));
    }

    // ─── STAGE FINAL : Retour à la position HOME ──────────────────────
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>(
        "return_home", ompl);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});
      stage->setGoal(cfg_.arm_home_pose);
      task_->add(std::move(stage));
    }
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open_gripper_after_home", joint_interp);
      stage->setGroup(cfg_.gripper_group);
      stage->setGoal(cfg_.gripper_open_pose);
      task_->add(std::move(stage));
    }

    RCLCPP_INFO(node_->get_logger(),
      "[Task] ✓ Pipeline construit avec %zu stages",
      task_->stages()->numChildren());
    return true;
  }

  // ──────────────────────────────────────────────────────────────────────
  //  ÉTAPE 3 : Planifier la task
  // ──────────────────────────────────────────────────────────────────────
  bool planTask()
  {
    RCLCPP_INFO(node_->get_logger(), "[Plan] ▶ Début de la planification...");
    try {
      const Eigen::Isometry3d tcp = tcpInParentIsometryForIk();
      if (!task_->planWithIkReassert(cfg_.max_solutions, tcp, tcp, tcpParentLinkForIk(), "object")) {
        RCLCPP_ERROR(node_->get_logger(), "[Plan] ✗ Planification échouée");
        return false;
      }
    } catch (const mtc::InitStageException& ex) {
      RCLCPP_ERROR(node_->get_logger(), "[Plan] ✗ InitStageException: %s", ex.what());
      return false;
    }

    RCLCPP_INFO(node_->get_logger(),
      "[Plan] ✓ Planification réussie — %zu solutions trouvées",
      task_->numSolutions());
    task_->introspection().publishSolution(*task_->solutions().front());
    return true;
  }

  // ──────────────────────────────────────────────────────────────────────
  //  ÉTAPE 4 : Exécuter la trajectoire
  // ──────────────────────────────────────────────────────────────────────
  bool executeTask()
  {
    auto result = task_->execute(*task_->solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
      RCLCPP_ERROR(node_->get_logger(),
        "[Exec] ✗ Exécution échouée (code %d)", result.val);
      return false;
    }
    RCLCPP_INFO(node_->get_logger(), "[Exec] ✓ Pick & Place terminé !");
    return true;
  }

  void run()
  {
    setupScene();

    if (!buildTask())  { RCLCPP_FATAL(node_->get_logger(), "Build failed");  return; }
    if (!planTask())   { RCLCPP_FATAL(node_->get_logger(), "Plan failed");   return; }
    if (!executeTask()){ RCLCPP_FATAL(node_->get_logger(), "Exec failed");   return; }
  }

private:
  bool refreshTcpFromModel(const moveit::core::RobotModelConstPtr& model) {
    if (cfg_.tcp_tool_frame_required && cfg_.tcp_tool_frame.empty()) {
      RCLCPP_ERROR(node_->get_logger(),
                   "[Task] tcp_tool_frame_required mais tcp_tool_frame vide — definir le lien TCP URDF.");
      tcp_cache_ready_ = false;
      return false;
    }
    const std::string tool = mtc_tutorial::resolveTcpToolFrame(cfg_.tcp_tool_frame, cfg_.eef_link);
    std::string ik_tip_link = cfg_.eef_link;
    if (const moveit::core::JointModelGroup* arm_jmg = model->getJointModelGroup(cfg_.arm_group)) {
      if (const kinematics::KinematicsBaseConstPtr& sol = arm_jmg->getSolverInstance()) {
        if (!sol->getTipFrames().empty()) {
          ik_tip_link = sol->getTipFrames().front();
          if (!ik_tip_link.empty() && ik_tip_link[0] == '/') {
            ik_tip_link = ik_tip_link.substr(1);
          }
        }
      }
    }
    if (model->hasEndEffector(cfg_.gripper_group)) {
      const moveit::core::JointModelGroup* eef_jmg = model->getEndEffector(cfg_.gripper_group);
      if (eef_jmg && eef_jmg->isEndEffector()) {
        const std::string srdf_tip = eef_jmg->getEndEffectorParentGroup().second;
        if (srdf_tip != ik_tip_link) {
          RCLCPP_WARN(node_->get_logger(),
                      "[Task] SRDF EEF parent_link '%s' != tip solveur arm '%s' — utilisation du solveur.",
                      srdf_tip.c_str(), ik_tip_link.c_str());
        }
      }
    }
    const auto r = mtc_tutorial::getTcpTransformForIkTipFrameFromDefaultState(model, tool, ik_tip_link);
    if (!r.ok) {
      RCLCPP_ERROR(node_->get_logger(), "[Task] getTcpTransformForIkTipFrame('%s', tip=%s): %s", tool.c_str(),
                   ik_tip_link.c_str(), r.error.c_str());
      tcp_cache_ready_ = false;
      return false;
    }
    std::string w;
    if (cfg_.tcp_warn_if_joint_not_fixed && !mtc_tutorial::tcpParentJointIsFixed(model, tool, &w)) {
      RCLCPP_WARN(node_->get_logger(), "[Task] TCP '%s': %s — FK à l’état défaut SRDF.", tool.c_str(), w.c_str());
    }
    tcp_parent_link_ = ik_tip_link;
    tcp_parent_T_tcp_ = r.parent_T_tcp;
    tcp_cache_ready_ = true;
    if (!tcp_logged_once_) {
      tcp_logged_once_ = true;
      const Eigen::AngleAxisd aa(r.parent_T_tcp.linear());
      RCLCPP_INFO(node_->get_logger(),
                  "[Task] TCP (URDF): tool=%s parent=%s t=(%.6f,%.6f,%.6f) rot_angle=%.6f rad",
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

  rclcpp::Node::SharedPtr   node_;
  RobotConfig               cfg_;
  std::unique_ptr<mtc_tutorial::MtcPlanningTask> task_;
  std::string tcp_parent_link_;
  Eigen::Isometry3d tcp_parent_T_tcp_{ Eigen::Isometry3d::Identity() };
  bool tcp_cache_ready_{ false };
  bool tcp_logged_once_{ false };
};

// ═══════════════════════════════════════════════════════════════════════════
//  MAIN
// ═══════════════════════════════════════════════════════════════════════════
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<PickPlaceNode>(options);

  // Exécuter en thread séparé pour ne pas bloquer le spin
  std::thread run_thread([&node]() {
    rclcpp::sleep_for(std::chrono::seconds(2));  // attendre que la scene soit prête
    node->run();
  });

  rclcpp::spin(node->getNodeBaseInterface());
  run_thread.join();
  rclcpp::shutdown();
  return 0;
}
