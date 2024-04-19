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

ControllerCallback MimikPipetteP200::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  ros_robotic_tools::PipetteCommandGoal action_goal;

  if (!task_builder::getPropertyValue(*solution.stage_ptr, task_builder::property_name::CONTROLLER_GOAL,
                                      action_goal.command))
    return nullptr;

  /**
   * Create Callback
   */
  return [&action_client = action_client_, action_goal](ControllerManager& controller_manager) {
    std::cout << "waiting for action lib server" << std::endl;
    action_client->waitForServer();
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
