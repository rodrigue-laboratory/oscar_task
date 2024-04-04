#include <mimik_task_space/controllers/tool/robotiq_fts300_sensor.h>

#include <robotiq_ft_sensor/sensor_accessor.h>

#include <mimik_task_space/mtc/property_helper.h>
#include <mimik_task_space/mtc/property_names.h>

namespace controllers {

RobotiqFTS300Sensor::RobotiqFTS300Sensor(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()
{
  service_client_ft_sensor_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(server_name_));
}

ExecuteTaskCallback RobotiqFTS300Sensor::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  robotiq_ft_sensor::sensor_accessor req;

  if (!mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::CONTROLLER_GOAL_NAME, req))
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client_ft_sensor = service_client_ft_sensor_,
          req = req](ControllerManager& controller_manager) mutable {
    if (!service_client_ft_sensor->call(req) || !req.response.success)
    {
      ROS_ERROR_STREAM("Failed to tare the ft sensor: " << req.response.res);
      return false;
    }

    // TODO create a controller that acts as a timer
    // make sure that the zeroed wrench has been sent and consumed by other nodes
    ros::Duration(0.2).sleep();

    return true;
  };
}

}  // namespace controllers
