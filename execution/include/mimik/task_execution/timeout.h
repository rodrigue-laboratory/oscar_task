#pragma once

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {
namespace timeout {

class Timeout : public ControllerBase
{
public:
  Timeout();

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(double timeout_seconds);
};

}  // namespace timeout
}  // namespace task_execution
}  // namespace mimik
