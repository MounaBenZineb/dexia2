#pragma once

#include <Eigen/Geometry>
#include <moveit/task_constructor/task.h>
#include <moveit/utils/moveit_error_code.h>
#include <string>

namespace mtc_tutorial {

/**
 * À appeler juste après mtc::Task::init() si vous enchaînez avec une boucle qui appelle compute()
 * vous-même (sans repasser par Task::plan(), qui ré-appelle init() et efface les IK frames).
 *
 * MoveIt Task Constructor réinitialise les PropertyMap de chaque stage dans Stage::init()
 * (reset + init depuis le parent), ce qui efface les setIKFrame() posés lors du montage de la tâche.
 * Sans réapplication, ComputeIK peut retomber sur un ik_frame hérité de l’interface (ex. SRDF /
 * ancien parent_link « gripper_left ») alors que le solveur du groupe arm ne connaît que grasp_frame.
 */
void reassertMtcToolIkAfterInit(moveit::task_constructor::Task& task,
                                const Eigen::Isometry3d& tcp_in_solver_tip_for_cartesian,
                                const Eigen::Isometry3d& grasp_ik_offset_in_solver_tip,
                                const std::string& solver_tip_link,
                                const std::string& place_collision_object_id);

/**
 * Sous-type de mtc::Task pour planifier sans perdre les setIKFrame après le init interne.
 *
 * Task::plan() appelle toujours init() en premier, ce qui efface les propriétés IK posées au montage.
 * Cette méthode reprend la boucle de plan() (init → réapplication IK → compute en boucle) pour que
 * la première itération voie déjà grasp_frame / TCP corrects.
 */
class MtcPlanningTask : public moveit::task_constructor::Task {
public:
  using Task::Task;

  moveit::core::MoveItErrorCode planWithIkReassert(
      size_t max_solutions, const Eigen::Isometry3d& tcp_in_solver_tip_for_cartesian,
      const Eigen::Isometry3d& grasp_ik_offset_in_solver_tip, const std::string& solver_tip_link,
      const std::string& place_collision_object_id);
};

}  // namespace mtc_tutorial
