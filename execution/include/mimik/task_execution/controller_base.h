#pragma once

#include <functional>
#include <moveit/macros/class_forward.h>
#include <mimik/task_execution/controller_manager.h>
#include <moveit/planning_scene/planning_scene.h>

#include <moveit_task_constructor_msgs/SubTrajectory.h>

namespace mimik {
namespace task_execution {

MOVEIT_CLASS_FORWARD(ControllerBase);
class ControllerBase
{
public:
  ControllerBase(){};

  virtual bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                   planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) = 0;
};

}  // namespace task_execution
}  // namespace mimik
