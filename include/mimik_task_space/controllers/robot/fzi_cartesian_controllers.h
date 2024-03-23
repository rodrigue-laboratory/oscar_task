#ifndef FZI_CARTESIAN_CONTROLLERS_H_
#define FZI_CARTESIAN_CONTROLLERS_H_

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>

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

namespace controllers {

constexpr std::size_t CARTESIAN_SPACE_DIMENSIONS = 6;

class FziExecuteCartesianForceController : public ControllerBase
{
public:
  FziExecuteCartesianForceController(ros::NodeHandle& nh, const std::string& controller_name,
                                     const std::string& ft_sensor_server_name,
                                     const std::string& task_space_start_server_name,
                                     const std::string& task_space_stop_server_name,
                                     const std::string& task_space_get_wrench_server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string controller_name_;
  const std::string ft_sensor_server_name_;
  const std::string task_space_start_server_name_;
  const std::string task_space_stop_server_name_;
  const std::string task_space_get_wrench_server_name_;

  std::string ctrl_feedback_sensor_wrench_topic_;

  std::shared_ptr<ros::Publisher> publisher_target_wrench_;

  std::shared_ptr<ros::ServiceClient> service_client_ft_sensor_;
  std::shared_ptr<ros::ServiceClient> service_client_controller_tare_gravity_;
  std::shared_ptr<ros::ServiceClient> service_client_start_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_stop_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_wrench_feedback_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>
      dyn_reconf_ctrl_config_;

  std::array<std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>,
             CARTESIAN_SPACE_DIMENSIONS>
      dyn_reconf_ctrl_cartesian_gains_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::SpatialPoseConfig>> dyn_reconf_ctrl_offset_pose_;
};

class FziStopCartesianForceController : public ControllerBase
{
public:
  FziStopCartesianForceController(const std::string& controller_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string controller_name_;
};

}  // namespace controllers
#endif  // FZI_CARTESIAN_CONTROLLERS_H_
