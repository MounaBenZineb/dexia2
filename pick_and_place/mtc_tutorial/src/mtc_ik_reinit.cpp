#include "mtc_tutorial/mtc_ik_reinit.hpp"

#include <chrono>
#include <exception>

#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/task.h>
#include <moveit/utils/moveit_error_code.h>

namespace mtc_tutorial {

namespace mtc = moveit::task_constructor;

void reassertMtcToolIkAfterInit(mtc::Task& task, const Eigen::Isometry3d& tcp_in_solver_tip_for_cartesian,
                                const Eigen::Isometry3d& grasp_ik_offset_in_solver_tip,
                                const std::string& solver_tip_link,
                                const std::string& place_collision_object_id) {
  mtc::ContainerBase* root = task.stages();
  if (root == nullptr) {
    return;
  }

  root->traverseRecursively([&](const mtc::Stage& st, unsigned int /*depth*/) -> bool {
    const std::string& name = st.name();

    if (const auto* mr = dynamic_cast<const mtc::stages::MoveRelative*>(&st)) {
      auto* m = const_cast<mtc::stages::MoveRelative*>(mr);
      m->setIKFrame(tcp_in_solver_tip_for_cartesian, solver_tip_link);
      return true;
    }

    if (const auto* mt = dynamic_cast<const mtc::stages::MoveTo*>(&st)) {
      if (name == "descend to object level") {
        auto* m = const_cast<mtc::stages::MoveTo*>(mt);
        m->setIKFrame(tcp_in_solver_tip_for_cartesian, solver_tip_link);
      }
      return true;
    }

    if (const auto* ik = dynamic_cast<const mtc::stages::ComputeIK*>(&st)) {
      auto* w = const_cast<mtc::stages::ComputeIK*>(ik);
      if (name == "place pose IK" || name == "place_ik") {
        w->setIKFrame(place_collision_object_id);
      } else if (name == "grasp pose IK" || name == "grasp_ik") {
        w->setIKFrame(grasp_ik_offset_in_solver_tip, solver_tip_link);
      }
      return true;
    }

    return true;
  });
}

moveit::core::MoveItErrorCode MtcPlanningTask::planWithIkReassert(
    size_t max_solutions, const Eigen::Isometry3d& tcp_in_solver_tip_for_cartesian,
    const Eigen::Isometry3d& grasp_ik_offset_in_solver_tip, const std::string& solver_tip_link,
    const std::string& place_collision_object_id) {
  struct ResetPreemptAtExit {
    mtc::Task* t;
    explicit ResetPreemptAtExit(mtc::Task* p) : t(p) {}
    ~ResetPreemptAtExit() {
      if (t) {
        t->resetPreemptRequest();
      }
    }
  } guard{static_cast<mtc::Task*>(this)};

  init();
  reassertMtcToolIkAfterInit(*static_cast<mtc::Task*>(this), tcp_in_solver_tip_for_cartesian,
                             grasp_ik_offset_in_solver_tip, solver_tip_link, place_collision_object_id);

  const auto success_or = [this](moveit::core::MoveItErrorCode error_code) -> moveit::core::MoveItErrorCode {
    if (numSolutions() > 0) {
      return moveit::core::MoveItErrorCode::SUCCESS;
    }
    printState();
    explainFailure();
    return error_code;
  };

  const double available_time = timeout();
  const auto start_time = std::chrono::steady_clock::now();

  while (canCompute() && (max_solutions == 0 || numSolutions() < max_solutions)) {
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() >= available_time) {
      return success_or(moveit::core::MoveItErrorCode::TIMED_OUT);
    }
    compute();
    try {
      introspection().publishTaskState();
    } catch (const std::exception&) {
      // introspection peut être indisponible selon la config ROS
    }
  }

  return success_or(moveit::core::MoveItErrorCode::PLANNING_FAILED);
}

}  // namespace mtc_tutorial
