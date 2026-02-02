#pragma once

#include <ros/ros.h>

#include <oscar/task_execution/controller_base.h>

#include <ros_pipette_tool/PipetteCommandAction.h>

namespace oscar {
namespace task_execution {

class UdeSPipetteP200 : public ControllerBase
{
public:
  UdeSPipetteP200(const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const ros_pipette_tool::PipetteCommandGoal& goal);

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<ros_pipette_tool::PipetteCommandAction>> action_client_;
};

}  // namespace task_execution
}  // namespace oscar
