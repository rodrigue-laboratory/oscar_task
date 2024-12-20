#pragma once

#include <mimik/task_execution/controller_base.h>
#include <mimik/task_execution/task_manager.h>

#include <ros/service_client.h>

namespace mimik {
namespace task_execution {
namespace move_to_solution {

class MoveToEndTrajectory : public ControllerBase
{
public:
  struct Parameters
  {
    planning_scene::PlanningScenePtr planning_scene;
    moveit::task_constructor::TaskPtr task;
  };

  MoveToEndTrajectory(TaskManagerPtr task_manager, const std::string& post_execute_controller_id);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(moveit::task_constructor::TaskPtr task, planning_scene::PlanningScenePtr planning_scene);

private:
  TaskManagerPtr task_manager_;

  const std::string post_execute_controller_id_;

  double timeout_ = 2;

  ros::ServiceClient client_;
};

}  // namespace move_to_solution
}  // namespace task_execution
}  // namespace mimik
