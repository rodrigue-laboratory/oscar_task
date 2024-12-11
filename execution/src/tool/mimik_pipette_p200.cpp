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

bool MimikPipetteP200::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  ros_robotic_tools::PipetteCommandGoal action_goal;

  if (!task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_GOAL,
                                             action_goal.command))
    return false;

  /**
   * Create Callback
   */
  std::cout << "waiting for action lib server" << std::endl;
  action_client_->waitForServer();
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
