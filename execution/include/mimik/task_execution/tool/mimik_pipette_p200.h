#pragma once

#include <ros/ros.h>

#include <mimik/task_execution/controller_base.h>

#include <ros_robotic_tools/PipetteCommandAction.h>

namespace mimik {
namespace task_execution {

class MimikPipetteP200 : public ControllerBase
{
public:
  MimikPipetteP200(const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const ros_robotic_tools::PipetteCommandGoal& goal);

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<ros_robotic_tools::PipetteCommandAction>> action_client_;
};

}  // namespace task_execution
}  // namespace mimik
