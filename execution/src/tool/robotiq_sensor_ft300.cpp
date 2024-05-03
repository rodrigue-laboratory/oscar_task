#include <mimik/task_execution/tool/robotiq_sensor_ft300.h>

#include <robotiq_ft_sensor/sensor_accessor.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

namespace mimik {
namespace task_execution {

RobotiqSensorFT300::RobotiqSensorFT300(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()
{
  service_client_ft_sensor_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(server_name_));
}

ControllerCallback RobotiqSensorFT300::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  robotiq_ft_sensor::sensor_accessor req;

  if (!task_builder::getPropertyValue(*solution.stage_ptr, task_builder::property_name::CONTROLLER_GOAL, req))
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client_ft_sensor = service_client_ft_sensor_,
          req = req](ControllerManager& controller_manager) mutable {
    ros::Duration(0.2).sleep();
    if (!service_client_ft_sensor->call(req) || !req.response.success)
    {
      ROS_ERROR_STREAM("Failed to tare the ft sensor: " << req.response.res);
      return false;
    }

    // TODO create a controller that acts as a timer
    // make sure that the zeroed wrench has been sent and consumed by other nodes
    ros::Duration(0.4).sleep();

    return true;
  };
}

}  // namespace task_execution
}  // namespace mimik
