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

ControllerCallback MtcExecuteTaskSolution::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal action_goal;
  action_goal.solution.task_id = solution.task_id;
  action_goal.solution.sub_trajectory.push_back(solution.sub_trajectory_msg);
  solution.scene->getPlanningSceneMsg(action_goal.solution.start_scene);

  /**
   * Create Callback
   */
  return [&action_client = action_client_, action_goal,
          &controller_name = controller_name_](ControllerManager& controller_manager) {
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

}  // namespace task_execution
}  // namespace mimik
