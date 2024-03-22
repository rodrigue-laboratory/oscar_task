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

class FziExecuteCartesianForceController : public ControllerBase
{
public:
  FziExecuteCartesianForceController(ros::NodeHandle& nh, const std::string& controller_name,
                                     const std::string& ft_sensor_server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string controller_name_;
  const std::string ft_sensor_server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_ft_sensor_;
  std::shared_ptr<ros::ServiceClient> service_client_controller_taring_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>
      dyn_reconf_ctrl_config_;

  std::array<std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>, 6>
      dyn_reconf_ctrl_cartesian_gains_;

  std::shared_ptr<dynamic_reconfigure::Client<cartesian_controller_base::SpatialPoseConfig>> dyn_reconf_ctrl_offset_pose_;
};
}  // namespace controllers
#endif  // FZI_CARTESIAN_CONTROLLERS_H_
