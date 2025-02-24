#include <mimik/task_execution/tool/mimik_pipette_p200.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

namespace mimik {
namespace task_execution {

MimikPipetteP200::MimikPipetteP200(const std::string& server_name) : server_name_(server_name), ControllerBase()
{
  action_client_ =
      std::make_shared<actionlib::SimpleActionClient<ros_robotic_tools::PipetteCommandAction>>(server_name_);
};

bool MimikPipetteP200::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  ros_robotic_tools::PipetteCommandGoal action_goal;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_GOAL,
                                                   action_goal.command);
  if (!success)
    return false;

  any_params = std::move(action_goal);

  return true;
}

bool MimikPipetteP200::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  auto& goal = std::any_cast<const ros_robotic_tools::PipetteCommandGoal&>(any_params);
  return run(goal);
}

bool MimikPipetteP200::run(const ros_robotic_tools::PipetteCommandGoal& goal)
{
  std::cout << "waiting for action lib server" << std::endl;
  action_client_->waitForServer();
  std::cout << "sending goal\n" << goal << std::endl;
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
