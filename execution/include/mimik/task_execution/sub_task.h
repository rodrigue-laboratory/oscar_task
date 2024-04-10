#pragma once

#include <moveit/task_constructor/stage.h>

#include <moveit/planning_scene/planning_scene.h>

namespace mimik {
namespace task_execution {

struct SubTaskSolution
{
  std::string task_id;
  const moveit::task_constructor::Stage* stage_ptr;
  planning_scene::PlanningScenePtr scene;
  moveit_task_constructor_msgs::SubTrajectory sub_trajectory_msg;
};

}  // namespace task_execution
}  // namespace mimik
