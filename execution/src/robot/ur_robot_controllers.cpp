#include <mimik/task_execution/robot/ur_robot_controllers.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/robot/ur_robot_controllers.h>

#include <ur_msgs/SetIO.h>
#include <ur_msgs/SetPayload.h>
#include <ur_msgs/SetSpeedSliderFraction.h>

namespace mimik {
namespace task_execution {
namespace ur_robot_controllers {

SetIO::SetIO(ros::NodeHandle& nh, const std::string& server_name) : server_name_(server_name), ControllerBase()

{
  service_client_ = std::make_shared<ros::ServiceClient>(nh.serviceClient<ur_msgs::SetIO>(server_name_));
}

ControllerCallback SetIO::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  ur_msgs::SetIORequest request;

  bool success = true;
  success &=
      task_builder::getPropertyValue(*solution.stage_ptr, task_builder::ur_robot_controllers::IO_REQUEST, request);

  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client = service_client_, request](ControllerManager& controller_manager) {
    ur_msgs::SetIO msg;
    msg.request = request;

    if (!service_client->call(msg) || !msg.response.success)
    {
      ROS_ERROR("Failed to call the ur_msgs::SetIO server");
      return false;
    }
    return true;
  };
}

SetPayload::SetPayload(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_ = std::make_shared<ros::ServiceClient>(nh.serviceClient<ur_msgs::SetPayload>(server_name_));
}

ControllerCallback SetPayload::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  ur_msgs::SetPayloadRequest request;

  bool success = true;
  success &=
      task_builder::getPropertyValue(*solution.stage_ptr, task_builder::ur_robot_controllers::PAYLOAD_REQUEST, request);

  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client = service_client_, request](ControllerManager& controller_manager) {
    ur_msgs::SetPayload msg;
    msg.request = request;

    if (!service_client->call(msg) || !msg.response.success)
    {
      ROS_ERROR("Failed to call the ur_msgs::SetPayload server");
      return false;
    }
    return true;
  };
}

SetSpeedSliderFraction::SetSpeedSliderFraction(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<ur_msgs::SetSpeedSliderFraction>(server_name_));
}

ControllerCallback SetSpeedSliderFraction::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  ur_msgs::SetSpeedSliderFractionRequest request;

  bool success = true;
  success &= task_builder::getPropertyValue(*solution.stage_ptr,
                                            task_builder::ur_robot_controllers::SPEED_SLIDER_FRACTION_REQUEST, request);

  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client = service_client_, request](ControllerManager& controller_manager) {
    ur_msgs::SetSpeedSliderFraction msg;
    msg.request = request;

    if (!service_client->call(msg) || !msg.response.success)
    {
      ROS_ERROR("Failed to call the ur_msgs::SetSpeedSliderFraction server");
      return false;
    }
    return true;
  };
}

}  // namespace ur_robot_controllers
}  // namespace task_execution
}  // namespace mimik
