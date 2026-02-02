#pragma once

#include <control_msgs/Robotiq2fGripperCommandAction.h>
#include <control_msgs/Robotiq2fGripperCommandGoal.h>

#include <oscar/task_execution/controller_base.h>

namespace oscar {
namespace task_execution {

class RobotiqGripper2f140 : public ControllerBase
{
public:
  RobotiqGripper2f140(const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const control_msgs::Robotiq2fGripperCommandGoal& goal);

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> action_client_;
};

}  // namespace task_execution
}  // namespace oscar
