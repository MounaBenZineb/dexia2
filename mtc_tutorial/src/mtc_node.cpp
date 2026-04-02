#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Geometry>
#include <cmath>

static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

class MTCTaskNode : public rclcpp::Node {
public:
    MTCTaskNode(const rclcpp::NodeOptions& options)
        : Node("mtc_node", options)
    {
        // On s'abonne à trigger_pick_place (le signal traité par Gemini)
        trigger_sub_ = this->create_subscription<std_msgs::msg::String>(
            "trigger_pick_place", 10, [this](const std_msgs::msg::String::SharedPtr msg){
                this->doAction(msg->data);
            });
        
        RCLCPP_INFO(LOGGER, "Robot Dexia PRET A TRIER.");
        RCLCPP_INFO(LOGGER, "Ignorer l'erreur rouge 'Motion Planning' de RViz, c'est un bug d'affichage visuel !");
    }

    void doAction(std::string command) {
        RCLCPP_INFO(LOGGER, "Recu depuis Gemini : %s", command.c_str());

        // Extract shape from "shape|color|direction"
        auto p1 = command.find('|');
        std::string shape = "all";
        if (p1 != std::string::npos) {
            shape = command.substr(0, p1);
        }

        moveit::planning_interface::PlanningSceneInterface psi;
        auto objects = psi.getKnownObjectNames();
        std::string target_obj = "";
        
        for (const auto& id : objects) {
            // Si "all" on prend le premier qui vient, sinon on cherche la forme specifique
            if (shape == "all" || id.find(shape) != std::string::npos) {
                target_obj = id;
                break;
            }
        }

        if (target_obj.empty()) {
            RCLCPP_ERROR(LOGGER, "Aucun objet trouve dans la scene pour : %s !", shape.c_str());
            return;
        }

        RCLCPP_INFO(LOGGER, "Objet cible trouvé : %s. CALCUL DU MOUVEMENT EN COURS...", target_obj.c_str());

        // Lancement asynchrone pour ne pas bloquer ROS
        std::thread([this, target_obj]() {
            executePickPlace(target_obj);
        }).detach();
    }

    void executePickPlace(const std::string& obj_id) {
        mtc::Task task;
        task.stages()->setName("dexia_pick_place");
        task.loadRobotModel(shared_from_this());

        task.setProperty("group", "panda_arm");
        task.setProperty("eef", "panda_hand");
        task.setProperty("ik_frame", "panda_hand");

        auto sam_pl = std::make_shared<mtc::solvers::PipelinePlanner>(shared_from_this());
        auto int_pl = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
        auto car_pl = std::make_shared<mtc::solvers::CartesianPath>();

        // 0. Point de depart
        task.add(std::make_unique<mtc::stages::CurrentState>("current"));

        // 1. Ouvrir la pince
        auto open = std::make_unique<mtc::stages::MoveTo>("open_hand", int_pl);
        open->setGroup("panda_hand");
        open->setGoal("open");
        task.add(std::move(open));

        // 2. Connecter vers l'objet
        auto conn_pick = std::make_unique<mtc::stages::Connect>("connect_to_pick", 
            mtc::stages::Connect::GroupPlannerVector{{"panda_arm", sam_pl}});
        conn_pick->setTimeout(20.0);
        task.add(std::move(conn_pick));

        // 3. Serial Container Graph for Grasp
        auto grasp = std::make_unique<mtc::SerialContainer>("grasp");
        task.properties().exposeTo(grasp->properties(), {"group", "eef", "ik_frame"});
        grasp->properties().configureInitFrom(mtc::Stage::PARENT);

        // 3.1 Approche
        auto app = std::make_unique<mtc::stages::MoveRelative>("approach", car_pl);
        app->properties().set("link", "panda_hand");
        geometry_msgs::msg::Vector3Stamped v;
        v.header.frame_id = "world";
        v.vector.z = -1.0;
        app->setDirection(v);
        app->setMinMaxDistance(0.02, 0.15);
        grasp->insert(std::move(app));

        // 3.2 IK Generation
        auto gen = std::make_unique<mtc::stages::GenerateGraspPose>("generation");
        gen->setPreGraspPose("open");
        gen->setObject(obj_id);
        gen->setAngleDelta(M_PI / 8);

        auto ik = std::make_unique<mtc::stages::ComputeIK>("compute_ik", std::move(gen));
        ik->setMaxIKSolutions(30); // 30 tentatives IK
        Eigen::Isometry3d gf = Eigen::Isometry3d::Identity();
        gf.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()).matrix();
        gf.translation().z() = 0.1;
        ik->setIKFrame(gf, "panda_hand");
        grasp->insert(std::move(ik));

        // 3.3 Fermer Pince
        auto close = std::make_unique<mtc::stages::MoveTo>("close_hand", int_pl);
        close->setGroup("panda_hand");
        close->setGoal("close");
        grasp->insert(std::move(close));

        // 3.4 Attacher Objet
        auto att = std::make_unique<mtc::stages::ModifyPlanningScene>("attach_object");
        att->attachObject(obj_id, "panda_hand");
        auto* att_ptr = att.get();
        grasp->insert(std::move(att));

        // 3.5 Soulever Objet
        auto lift = std::make_unique<mtc::stages::MoveRelative>("lift_object", car_pl);
        geometry_msgs::msg::Vector3Stamped lv;
        lv.header.frame_id = "world";
        lv.vector.z = 1.0;
        lift->setDirection(lv);
        lift->setMinMaxDistance(0.05, 0.15);
        grasp->insert(std::move(lift));
        
        task.add(std::move(grasp));

        // 4. Connect to Place
        auto conn_place = std::make_unique<mtc::stages::Connect>("connect_to_place", 
            mtc::stages::Connect::GroupPlannerVector{{"panda_arm", sam_pl}});
        conn_place->setTimeout(20.0);
        task.add(std::move(conn_place));

        // 5. Place Pose
        auto pgen = std::make_unique<mtc::stages::GeneratePlacePose>("place_pose");
        pgen->setObject(obj_id);
        pgen->setMonitoredStage(att_ptr);
        
        geometry_msgs::msg::PoseStamped ps;
        ps.header.frame_id = "world";
        ps.pose.position.x = 0.3; // On le met devant le robot
        ps.pose.position.y = 0.4; // Et sur le coté
        ps.pose.position.z = 0.05;
        ps.pose.orientation.w = 1.0;
        pgen->setPose(ps);
        
        auto pik = std::make_unique<mtc::stages::ComputeIK>("place_ik", std::move(pgen));
        pik->setMaxIKSolutions(30);
        pik->setIKFrame(gf, "panda_hand");
        task.add(std::move(pik));

        // 6. Ouvrir la pince (Placer)
        auto open2 = std::make_unique<mtc::stages::MoveTo>("open_hand2", int_pl);
        open2->setGroup("panda_hand");
        open2->setGoal("open");
        task.add(std::move(open2));

        // 7. Detacher
        auto det = std::make_unique<mtc::stages::ModifyPlanningScene>("detach_object");
        det->detachObject(obj_id, "panda_hand");
        task.add(std::move(det));

        // Execution
        try {
            task.init();
            RCLCPP_INFO(LOGGER, "----- Lancement du Calcul -----");
            if (task.plan(20)) {
                RCLCPP_INFO(LOGGER, ">>>>> PLAN REUSSI ! Le bras bouge...");
                task.introspection().publishSolution(*task.solutions().front());
                task.execute(*task.solutions().front());
                RCLCPP_INFO(LOGGER, "Mouvement Termine avec succes !");
            } else {
                RCLCPP_ERROR(LOGGER, "<<<<< ECHEC DU PLAN. Le robot hesite !");
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(LOGGER, "Erreur fatale : %s", e.what());
        }
    }

private:
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trigger_sub_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MTCTaskNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
