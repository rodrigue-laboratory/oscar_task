#pragma once

#include <ros/ros.h>

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {

class RobotiqSensorFT300 : public ControllerBase
{
public:
  RobotiqSensorFT300(ros::NodeHandle& nh, const std::string& server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_ft_sensor_;
};

}  // namespace task_execution
}  // namespace mimik
