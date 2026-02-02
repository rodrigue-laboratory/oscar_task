#pragma once

#include <ros/ros.h>

#include <oscar/task_execution/controller_base.h>

#include <robotiq_ft_sensor/sensor_accessor.h>

namespace oscar {
namespace task_execution {

class RobotiqSensorFT300 : public ControllerBase
{
public:
  RobotiqSensorFT300(ros::NodeHandle& nh, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const robotiq_ft_sensor::sensor_accessorRequest& request);

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_ft_sensor_;
};

}  // namespace task_execution
}  // namespace oscar
