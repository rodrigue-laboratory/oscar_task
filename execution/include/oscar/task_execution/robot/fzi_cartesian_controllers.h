#pragma once

// Oscar Task Space
#include <oscar/task_execution/controller_base.h>

// Moveit Task Constructor
#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

#include <robotiq_ft_sensor/sensor_accessor.h>
#include <std_srvs/Trigger.h>
#include <ros/ros.h>

#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SetKinematicChainOffsets.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/client.h>
#include <geometry_msgs/WrenchStamped.h>

namespace oscar {
namespace task_execution {
namespace fzi_cartesian_controllers {

constexpr std::size_t CARTESIAN_SPACE_DIMENSIONS = 6;

class StartForceController : public ControllerBase
{
public:
  struct Parameters
  {
    cartesian_controller_base::CartesianControllerConfig controller_config;
    std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS> pd_gains;
    cartesian_controller_base::SetKinematicChainOffsetsRequest chain_offsets_request;
  };

  StartForceController(ros::NodeHandle& nh, const std::string& controller_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const cartesian_controller_base::CartesianControllerConfig& controller_config,
           const std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS>& pd_gains,
           const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets_request,
           ControllerManager& controller_manager);

private:
  const std::string controller_name_;

  std::string ctrl_feedback_sensor_wrench_topic_;

  std::shared_ptr<ros::ServiceClient> service_client_controller_tare_gravity_;
  std::shared_ptr<ros::ServiceClient> service_client_controller_set_chain_offsets_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>
      dyn_reconf_ctrl_config_;

  std::array<std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>,
             CARTESIAN_SPACE_DIMENSIONS>
      dyn_reconf_ctrl_cartesian_gains_;
};

class StopForceController : public ControllerBase
{
public:
  StopForceController(const std::string& controller_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(ControllerManager& controller_manager);

private:
  const std::string controller_name_;
};

class SendWrench : public ControllerBase
{
public:
  SendWrench(ros::NodeHandle& nh, const std::string& controller_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const geometry_msgs::WrenchStamped& wrench);

private:
  const std::string controller_name_;
  std::shared_ptr<ros::Publisher> publisher_target_wrench_;
};

}  // namespace fzi_cartesian_controllers
}  // namespace task_execution
}  // namespace oscar
