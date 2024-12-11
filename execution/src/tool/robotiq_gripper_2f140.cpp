#include <mimik/task_execution/tool/robotiq_gripper_2f140.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

// control_msgs
#include <control_msgs/Robotiq2fGripperCommandGoal.h>
#include <control_msgs/Robotiq2fGripperCommandAction.h>

namespace mimik {
namespace task_execution {

RobotiqGripper2f140::RobotiqGripper2f140(const std::string& server_name) : server_name_(server_name), ControllerBase()
{
  action_client_ =
      std::make_shared<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>>(server_name_);
};

bool RobotiqGripper2f140::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                              planning_scene::PlanningSceneConstPtr planning_scene,
                              ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  control_msgs::Robotiq2fGripperCommandGoal action_goal;

  if (!task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_GOAL,
                                             action_goal.command))
    return false;

  /**
   * Create Callback
   */
  std::cout << "goal:\n" << action_goal << std::endl;
  std::cout << "gap_size = " << action_goal.command.gap_size << std::endl;
  std::cout << "gap_size_offset = " << action_goal.command.gap_size_offset << std::endl;
  std::cout << "speed = " << action_goal.command.speed << std::endl;
  std::cout << "effort_scaling = " << action_goal.command.effort_scaling << std::endl;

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

  // Validate position
  auto result = action_client_->getResult();
  std::cout << "result" << std::endl;
  std::cout << "------" << std::endl;
  std::cout << "gap_size     = " << result->gap_size << std::endl;
  std::cout << "effort       = " << result->effort << std::endl;
  std::cout << "reached_goal = " << static_cast<bool>(result->reached_goal) << std::endl;
  std::cout << "stalled      = " << static_cast<bool>(result->stalled) << std::endl;

  // We should detect a grasped object
  if (action_goal.command.gap_size_offset)
  {
    if (!result->stalled)
    {
      ROS_ERROR("Gripper should have detected a grasped object");
      return false;
    }
  }

  // Validate end position
  if (!result->reached_goal)
  {
    double gap_error = action_goal.command.gap_size - result->gap_size;
    ROS_ERROR_STREAM("Target gap size is " << action_goal.command.gap_size << ". Current is " << result->gap_size
                                           << ". Error is " << gap_error << ".");
    return false;
  }

  return true;
}

}  // namespace task_execution
}  // namespace mimik
