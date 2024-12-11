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

bool SetIO::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */

  ur_msgs::SetIORequest request;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::ur_robot_controllers::IO_REQUEST, request);

  if (!success)
    return false;

  /**
   * Create Callback
   */
  ur_msgs::SetIO msg;
  msg.request = request;

  if (!service_client_->call(msg) || !msg.response.success)
  {
    ROS_ERROR("Failed to call the ur_msgs::SetIO server");
    return false;
  }
  return true;
}

SetPayload::SetPayload(ros::NodeHandle& nh, const std::string& server_name,
                       const geometry_msgs::InertiaStamped& current_inertia)
  : server_name_(server_name), current_inertia_(current_inertia), ControllerBase()

{
  service_client_ = std::make_shared<ros::ServiceClient>(nh.serviceClient<ur_msgs::SetPayload>(server_name_));
}

bool SetPayload::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                     planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */

  task_builder::ur_robot_controllers::PayloadOperation op;
  std::vector<geometry_msgs::InertiaStamped> object_inertias;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::ur_robot_controllers::PAYLOAD_INERTIAS,
                                                   object_inertias);
  success &=
      task_builder::getPropertyValueReverse(properties, task_builder::ur_robot_controllers::PAYLOAD_OPERATION, op);

  if (!success)
    return false;

  if (!planning_scene->knowsFrameTransform(current_inertia_.header.frame_id))
  {
    ROS_ERROR_STREAM("cannot get transform from planning scene: " << current_inertia_.header.frame_id);
    return false;
  }

  auto tf_ref_global = planning_scene->getFrameTransform(current_inertia_.header.frame_id).inverse();

  // CoM numerator (m * d) of current inertia
  Eigen::Vector3d vector_total_com =
      Eigen::Vector3d(current_inertia_.inertia.com.x, current_inertia_.inertia.com.y, current_inertia_.inertia.com.z) *
      current_inertia_.inertia.m;

  // CoM numerator of objects in the current_inertia_ frame
  double total_mass = current_inertia_.inertia.m;
  for (const auto& inertia : object_inertias)
  {
    if (!planning_scene->knowsFrameTransform(inertia.header.frame_id))
    {
      ROS_ERROR_STREAM("cannot get transform from planning scene: " << inertia.header.frame_id);
      return false;
    }

    Eigen::Vector3d vector_object_com =
        Eigen::Vector3d(inertia.inertia.com.x, inertia.inertia.com.y, inertia.inertia.com.z);
    Eigen::Vector3d vector_global_object_com =
        planning_scene->getFrameTransform(inertia.header.frame_id) * vector_object_com;
    Eigen::Vector3d vector_ref_object_com = tf_ref_global * vector_global_object_com;

    if (op == task_builder::ur_robot_controllers::PayloadOperation::ADD)
    {
      // add to current CoM
      vector_total_com += vector_ref_object_com * inertia.inertia.m;
      total_mass += inertia.inertia.m;
    }
    else
    {
      // substract from CoM
      vector_total_com -= vector_ref_object_com * inertia.inertia.m;
      total_mass -= inertia.inertia.m;
    }
  }

  // CoM = num / m
  if (total_mass == 0.0)
  {
    ROS_ERROR_STREAM("Cannot update CoM with an empty mass: " << total_mass);
    return false;
  }

  vector_total_com = vector_total_com / total_mass;

  // update current inertia
  current_inertia_.inertia.m = total_mass;
  current_inertia_.inertia.com.x = vector_total_com.x();
  current_inertia_.inertia.com.y = vector_total_com.y();
  current_inertia_.inertia.com.z = vector_total_com.z();

  // convert to ur payload
  ur_msgs::SetPayloadRequest request;
  request.mass = total_mass;
  request.center_of_gravity.x = vector_total_com.x();
  request.center_of_gravity.y = vector_total_com.y();
  request.center_of_gravity.z = vector_total_com.z();

  /**
   * Create Callback
   */
  ur_msgs::SetPayload msg;
  msg.request = request;

  if (!service_client_->call(msg) || !msg.response.success)
  {
    ROS_ERROR("Failed to call the ur_msgs::SetPayload server");
    return false;
  }
  return true;
}

SetSpeedSliderFraction::SetSpeedSliderFraction(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<ur_msgs::SetSpeedSliderFraction>(server_name_));
}

bool SetSpeedSliderFraction::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                 planning_scene::PlanningSceneConstPtr planning_scene,
                                 ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  ur_msgs::SetSpeedSliderFractionRequest request;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::ur_robot_controllers::SPEED_SLIDER_FRACTION_REQUEST, request);

  if (!success)
    return false;

  /**
   * Create Callback
   */
  ur_msgs::SetSpeedSliderFraction msg;
  msg.request = request;

  if (!service_client_->call(msg) || !msg.response.success)
  {
    ROS_ERROR("Failed to call the ur_msgs::SetSpeedSliderFraction server");
    return false;
  }
  return true;
}

}  // namespace ur_robot_controllers
}  // namespace task_execution
}  // namespace mimik
