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

bool MtcExecuteTaskSolution::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                 planning_scene::PlanningSceneConstPtr planning_scene,
                                 ControllerManager& controller_manager)
{
  /**
   * Prepare Parameters
   */
  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal action_goal;
  action_goal.solution.task_id = sub_trajectory.info.id;
  action_goal.solution.sub_trajectory.push_back(sub_trajectory);

  // The scene is currently not needed
  // solution.scene->getPlanningSceneMsg(action_goal.solution.start_scene);

  std::cout << "waypoints: " << action_goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size()
            << std::endl;

  // start controller
  controller_manager.startController(controller_name_);

  // send goal
  // std::cout << "waiting for action lib server" << std::endl;
  // action_client->waitForServer();
  std::cout << "sending goal" << std::endl;
  action_client_->sendGoal(action_goal);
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
