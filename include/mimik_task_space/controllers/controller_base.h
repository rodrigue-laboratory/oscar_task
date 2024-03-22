#ifndef CONTROLLER_BASE_H_
#define CONTROLLER_BASE_H_

#include <functional>

#include <moveit/task_constructor/stage.h>
#include <moveit_msgs/PlanningScene.h>

#include <mimik_task_space/controllers/execute_task_callback.h>

namespace controllers {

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
  ControllerBase(){};

  virtual ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) = 0;
};
}  // namespace controllers

#endif  // CONTROLLER_BASE_H_
