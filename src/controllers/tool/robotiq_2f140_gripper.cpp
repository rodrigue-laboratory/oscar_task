#include <mimik_task_space/controllers/tool/robotiq_2f140_gripper.h>

#include <mimik_task_space/mtc/property_helper.h>

// control_msgs
#include <control_msgs/Robotiq2fGripperCommandGoal.h>
#include <control_msgs/Robotiq2fGripperCommandAction.h>

namespace controllers {

ExecuteTaskCallback robotiq2f140Gripper(const std::string& task_id, const moveit::task_constructor::Stage* stage_ptr,
                                        const std::string& controller_name, moveit_msgs::PlanningScene& scene_msg,
                                        const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory_msg)
{
  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> action_client;
  control_msgs::Robotiq2fGripperCommandGoal action_goal;

  if (!mtc::getPropertyValue(*stage_ptr, "controller_action_client", action_client))
    return nullptr;
  if (!mtc::getPropertyValue(*stage_ptr, "controller_goal", action_goal.command))
    return nullptr;

  // Create callback
  return [action_client, action_goal](ControllerManager& controller_manager) {
    std::cout << "goal:\n" << action_goal << std::endl;
    std::cout << "gap_size = " << action_goal.command.gap_size << std::endl;
    std::cout << "gap_size_offset = " << action_goal.command.gap_size_offset << std::endl;
    std::cout << "speed = " << action_goal.command.speed << std::endl;
    std::cout << "effort_scaling = " << action_goal.command.effort_scaling << std::endl;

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

    // Validate position
    auto result = action_client->getResult();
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
  };
}

}  // namespace controllers
