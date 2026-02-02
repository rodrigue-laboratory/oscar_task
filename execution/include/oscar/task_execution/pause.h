#pragma once

#include <oscar/task_execution/controller_base.h>

namespace oscar {
namespace task_execution {
namespace pause {

class Pause : public ControllerBase
{
public:
  Pause();

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run();
};

}  // namespace pause
}  // namespace task_execution
}  // namespace oscar
