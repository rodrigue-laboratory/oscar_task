#include <mimik/task_execution/robot/mtc_execute_task_solution.h>

#include <mimik/task_builder/property_helper.h>

namespace mimik {
namespace task_execution {

MtcExecuteTaskSolution::MtcExecuteTaskSolution(const std::string& controller_name, const std::string& server_name)
  : controller_name_(controller_name), server_name_(server_name), ControllerBase()
{
  action_client_ =
      std::make_shared<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>>(
          server_name_);
};

bool MtcExecuteTaskSolution::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                               planning_scene::PlanningSceneConstPtr planning_scene,
                                               std::any& any_params)
{
  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal action_goal;
  action_goal.solution.task_id = sub_trajectory.info.id;
  action_goal.solution.sub_trajectory.push_back(sub_trajectory);

  std::cout << "waypoints: " << action_goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size()
            << std::endl;

  any_params = std::move(action_goal);
  return true;
}

bool MtcExecuteTaskSolution::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  auto& goal = std::any_cast<const moveit_task_constructor_msgs::ExecuteTaskSolutionGoal&>(any_params);
  return run(goal, controller_manager);
}

bool MtcExecuteTaskSolution::run(const moveit_task_constructor_msgs::ExecuteTaskSolutionGoal& goal,
                                 ControllerManager& controller_manager)
{
  // start controller
  controller_manager.startController(controller_name_);

  // send goal
  std::cout << "sending goal" << std::endl;
  action_client_->sendGoal(goal);
  action_client_->waitForResult();

  if (action_client_->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
  {
    ROS_FATAL_STREAM(action_client_->getState().toString());
    return false;
  }
  return true;
}

}  // namespace task_execution
}  // namespace mimik
