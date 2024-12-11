#pragma once

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {
namespace timeout {

class Timeout : public ControllerBase
{
public:
  Timeout();

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;
};

}  // namespace timeout
}  // namespace task_execution
}  // namespace mimik
