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
  MoveToEndTrajectory(TaskManagerPtr task_manager, const std::string& post_execute_controller_id);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  TaskManagerPtr task_manager_;

  const std::string post_execute_controller_id_;

  double timeout_ = 2;

  ros::ServiceClient client_;
};

}  // namespace move_to_solution
}  // namespace task_execution
}  // namespace mimik
