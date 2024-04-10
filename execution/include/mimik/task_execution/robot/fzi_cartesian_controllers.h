#pragma once

// Mimik Task Space
#include <mimik/task_execution/controller_base.h>

// Moveit Task Constructor
#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

#include <robotiq_ft_sensor/sensor_accessor.h>
#include <std_srvs/Trigger.h>
#include <ros/ros.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SpatialPoseConfig.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/client.h>

namespace mimik {
namespace task_execution {
namespace fzi_cartesian_controllers {

constexpr std::size_t CARTESIAN_SPACE_DIMENSIONS = 6;

class StartForceController : public ControllerBase
{
public:
  StartForceController(ros::NodeHandle& nh, const std::string& controller_name);

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;

private:
  const std::string controller_name_;

  std::string ctrl_feedback_sensor_wrench_topic_;

  std::shared_ptr<ros::ServiceClient> service_client_controller_tare_gravity_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>
      dyn_reconf_ctrl_config_;

  std::array<std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>,
             CARTESIAN_SPACE_DIMENSIONS>
      dyn_reconf_ctrl_cartesian_gains_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::SpatialPoseConfig>> dyn_reconf_ctrl_offset_pose_;
};

class StopForceController : public ControllerBase
{
public:
  StopForceController(const std::string& controller_name);

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;

private:
  const std::string controller_name_;
};

class SendWrench : public ControllerBase
{
public:
  SendWrench(ros::NodeHandle& nh, const std::string& controller_name);

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;

private:
  const std::string controller_name_;
  std::shared_ptr<ros::Publisher> publisher_target_wrench_;
};

}  // namespace fzi_cartesian_controllers
}  // namespace task_execution
}  // namespace mimik
