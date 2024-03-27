#include <mimik_task_space/controllers/tool/robotiq_fts300_sensor.h>

#include <robotiq_ft_sensor/sensor_accessor.h>

namespace controllers {

RobotiqFTS300SensorTare::RobotiqFTS300SensorTare(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()
{
  service_client_ft_sensor_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(server_name_));
}

ExecuteTaskCallback RobotiqFTS300SensorTare::generateCallback(const SubTaskSolution& sub_solution)
{
  /**
   * Prepare Parameters
   */
  robotiq_ft_sensor::sensor_accessor req;
  req.request.command_id = req.request.COMMAND_SET_ZERO;

  /**
   * Create Callback
   */
  return [&service_client_ft_sensor = service_client_ft_sensor_, req = req](ControllerManager& controller_manager) {
    if (!service_client_ft_sensor->call(req) || !req.response.success)
    {
      ROS_ERROR("Failed to tare the ft sensor");
      return false;
    }

    return true;
  };
}

}  // namespace controllers
