#ifndef CONTROLLER_BASE_H_
#define CONTROLLER_BASE_H_

#include <functional>
#include <mimik_task_space/controllers/controller_manager.h>

#include <moveit/task_constructor/stage.h>
#include <moveit_msgs/PlanningScene.h>

namespace controllers {

using ExecuteTaskCallback = std::function<bool(ControllerManager& controller_manager)>;

struct SubTaskSolution
{
  std::string task_id;
  const moveit::task_constructor::Stage* stage_ptr;
  std::string controller_name;
  moveit_msgs::PlanningScene scene_msg;
  moveit_task_constructor_msgs::SubTrajectory sub_trajectory_msg;
};

class ControllerBase
{
public:
  ControllerBase() = default;

  virtual ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) = 0;
};
}  // namespace controllers

#endif  // CONTROLLER_BASE_H_
