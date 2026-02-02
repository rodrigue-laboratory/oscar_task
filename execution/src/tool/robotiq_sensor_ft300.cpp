#include <oscar/task_execution/tool/robotiq_sensor_ft300.h>

#include <oscar/task_builder/property_helper.h>
#include <oscar/task_builder/property_names.h>

namespace oscar {
namespace task_execution {

RobotiqSensorFT300::RobotiqSensorFT300(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()
{
  service_client_ft_sensor_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(server_name_));
}

bool RobotiqSensorFT300::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                           planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  robotiq_ft_sensor::sensor_accessorRequest req;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_GOAL, req);

  if (!success)
    return false;

  any_params = std::move(req);

  return true;
}
bool RobotiqSensorFT300::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  auto& request = std::any_cast<const robotiq_ft_sensor::sensor_accessorRequest&>(any_params);
  return run(request);
}

bool RobotiqSensorFT300::run(const robotiq_ft_sensor::sensor_accessorRequest& request)
{
  /**
   * Create Callback
   */
  robotiq_ft_sensor::sensor_accessorResponse response;
  ros::Duration(0.2).sleep();
  if (!service_client_ft_sensor_->call(request, response) || !response.success)
  {
    ROS_ERROR_STREAM("Failed to tare the ft sensor: " << response.res);
    return false;
  }

  // TODO create a controller that acts as a timer
  // make sure that the zeroed wrench has been sent and consumed by other nodes
  ros::Duration(0.4).sleep();

  return true;
}

}  // namespace task_execution
}  // namespace oscar
