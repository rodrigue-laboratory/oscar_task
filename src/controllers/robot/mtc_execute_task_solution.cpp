#include <mimik_task_space/controllers/robot/mtc_execute_task_solution.h>

#include <mimik_task_space/mtc/property_helper.h>

#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

namespace controllers {

ExecuteTaskCallback mtcExecuteTaskSolution(const std::string& task_id, const moveit::task_constructor::Stage* stage_ptr,
                                           const std::string& controller_name, moveit_msgs::PlanningScene& scene_msg,
                                           const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory_msg)
{
  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> action_client;
  if (!mtc::getPropertyValue(*stage_ptr, "controller_action_client", action_client))
    return nullptr;

  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal action_goal;
  action_goal.solution.task_id = task_id;
  action_goal.solution.start_scene = scene_msg;
  action_goal.solution.sub_trajectory.push_back(sub_trajectory_msg);

  // Create callback
  return [action_client, action_goal, controller_name](ControllerManager& controller_manager) {
    std::cout << "waypoints: " << action_goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size()
              << std::endl;

    // start controller
    controller_manager.startController(controller_name);

    // send goal
    // std::cout << "waiting for action lib server" << std::endl;
    // action_client->waitForServer();
    std::cout << "sending goal" << std::endl;
    action_client->sendGoal(action_goal);
    action_client->waitForResult();

    if (action_client->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
    {
      ROS_FATAL_STREAM(action_client->getState().toString());
      return false;
    }
    return true;
  };
}

}  // namespace controllers
