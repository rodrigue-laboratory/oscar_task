#pragma once

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {
namespace pause {

class Pause : public ControllerBase
{
public:
  Pause();

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;
};

}  // namespace pause
}  // namespace task_execution
}  // namespace mimik
