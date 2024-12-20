#pragma once

// Mimik Task Space
#include <mimik/task_execution/controller_base.h>

#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

namespace mimik {
namespace task_execution {

class MtcExecuteTaskSolution : public ControllerBase
{
public:
  MtcExecuteTaskSolution(const std::string& controller_name, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const moveit_task_constructor_msgs::ExecuteTaskSolutionGoal& goal, ControllerManager& controller_manager);

private:
  const std::string controller_name_;
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> action_client_;
};

}  // namespace task_execution
}  // namespace mimik
