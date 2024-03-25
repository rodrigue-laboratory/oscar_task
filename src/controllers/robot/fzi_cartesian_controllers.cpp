#include <mimik_task_space/controllers/robot/fzi_cartesian_controllers.h>

#include <mimik_task_space/mtc/fzi_cartesian_controllers.h>
#include <mimik_task_space/mtc/property_helper.h>

#include <task_space_feedback/StartFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

namespace controllers {

namespace {

bool isTargetWrenchedReached(double current, double target)
{
  if (std::abs(target) == 0.0)
    return true;

  // positive target
  if (target >= 0.0)
  {
    if (current >= target)
      return true;
  }
  // negative target
  else
  {
    if (target >= current)
      return true;
  }

  return false;
}

void printTargetWrenchStatus(double current, double target, const std::string& wrench_type,
                             const std::string wrench_unit)
{
  if (std::abs(target) == 0.0)
    return;

  ROS_ERROR("Failed to apply %f %s to target, max %s applied was %f %s", target, wrench_unit.c_str(),
            wrench_type.c_str(), current, wrench_unit.c_str());
}

void printTargetWrenchTorqueStatus(double current, double target)
{
  printTargetWrenchStatus(current, target, "torque", "N/m");
}

void printTargetWrenchForceStatus(double current, double target)
{
  printTargetWrenchStatus(current, target, "force", "N");
}

}  // namespace

FziExecuteCartesianForceController::FziExecuteCartesianForceController(
    ros::NodeHandle& nh, const std::string& controller_name, const std::string& ft_sensor_server_name,
    const std::string& task_space_start_server_name, const std::string& task_space_stop_server_name,
    const std::string& task_space_get_wrench_server_name)

  : controller_name_(controller_name)
  , ft_sensor_server_name_(ft_sensor_server_name)
  , task_space_start_server_name_(task_space_start_server_name)
  , task_space_stop_server_name_(task_space_stop_server_name)
  , task_space_get_wrench_server_name_(task_space_get_wrench_server_name)
  , ControllerBase()
{
  std::string ctrl_signal_tare_gravity_topic = "/" + controller_name_ + "/signal_taring";
  std::string ctrl_solver_topic = "/" + controller_name_ + "/solver";
  std::string ctrl_end_effector_transform_offset_topic = "/" + controller_name_ + "/end_effector_transform_offset";
  std::string ctrl_target_wrench_topic = "/" + controller_name_ + "/target_wrench";

  ctrl_feedback_sensor_wrench_topic_ = "/" + controller_name_ + "/current_sensor_wrench";

  std::array<std::string, CARTESIAN_SPACE_DIMENSIONS> ctrl_cartesian_gains;
  // static_assert(sizeof(dyn_reconf_ctrl_cartesian_gains_) == sizeof(ctrl_cartesian_gains), "sizes do not match");
  ctrl_cartesian_gains[0] = "/" + controller_name_ + "/pd_gains/trans_x";
  ctrl_cartesian_gains[1] = "/" + controller_name_ + "/pd_gains/trans_y";
  ctrl_cartesian_gains[2] = "/" + controller_name_ + "/pd_gains/trans_z";
  ctrl_cartesian_gains[3] = "/" + controller_name_ + "/pd_gains/rot_x";
  ctrl_cartesian_gains[4] = "/" + controller_name_ + "/pd_gains/rot_y";
  ctrl_cartesian_gains[5] = "/" + controller_name_ + "/pd_gains/rot_z";

  publisher_target_wrench_ =
      std::make_shared<ros::Publisher>(nh.advertise<geometry_msgs::WrenchStamped>(ctrl_target_wrench_topic, 1));

  service_client_ft_sensor_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(ft_sensor_server_name_));

  service_client_controller_tare_gravity_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(ctrl_signal_tare_gravity_topic));

  service_client_start_feedback_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<task_space_feedback::StartFeedback>(task_space_start_server_name_));

  service_client_stop_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(task_space_stop_server_name_));

  service_client_wrench_feedback_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<task_space_feedback::GetWrenchFeedback>(task_space_get_wrench_server_name_));

  dyn_reconf_ctrl_config_ =
      std::make_shared<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>(
          ctrl_solver_topic);

  for (std::size_t i = 0; i < dyn_reconf_ctrl_cartesian_gains_.size(); ++i)
  {
    dyn_reconf_ctrl_cartesian_gains_[i] =
        std::make_shared<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>(ctrl_cartesian_gains[i]);
  }

  dyn_reconf_ctrl_offset_pose_ =
      std::make_shared<dynamic_reconfigure::Client<cartesian_controller_base::SpatialPoseConfig>>(
          ctrl_end_effector_transform_offset_topic);
}

ExecuteTaskCallback FziExecuteCartesianForceController::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  geometry_msgs::WrenchStamped target_wrench;
  cartesian_controller_base::CartesianControllerConfig controller_config;
  std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS> pd_gains;
  cartesian_controller_base::SpatialPoseConfig spatial_pose_config;

  bool success = true;

  success &= mtc::getPropertyValue(*solution.stage_ptr,
                                   mtc::property_name::fzi_cartesian_controllers::TARGET_WRENCH_CONFIG, target_wrench);
  success &= mtc::getPropertyValue(*solution.stage_ptr,
                                   mtc::property_name::fzi_cartesian_controllers::CARTESIAN_CONTROLLER_CONFIG,
                                   controller_config);
  success &= mtc::getPropertyValue(*solution.stage_ptr,
                                   mtc::property_name::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);
  success &= mtc::getPropertyValue(*solution.stage_ptr,
                                   mtc::property_name::fzi_cartesian_controllers::SPATIAL_POSE_CONFIG_CONFIG,
                                   spatial_pose_config);
  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&publish_target_wrench = publisher_target_wrench_,                            //
          &service_client_ft_sensor = service_client_ft_sensor_,                        //
          &service_client_ctrl_tare_gravity = service_client_controller_tare_gravity_,  //
          &service_client_start_feedback = service_client_start_feedback_,              //
          &service_client_stop_feedback = service_client_stop_feedback_,                //
          &service_client_wrench_feedback = service_client_wrench_feedback_,            //
          &dyn_reconf_config = dyn_reconf_ctrl_config_,                                 //
          &dyn_reconf_gains = dyn_reconf_ctrl_cartesian_gains_,                         //
          &dyn_reconf_offset_pose = dyn_reconf_ctrl_offset_pose_,                       //
          &controller_name = controller_name_,                                          //
          target_wrench, controller_config, pd_gains, spatial_pose_config,
          &ctrl_feedback_sensor_wrench_topic =
              ctrl_feedback_sensor_wrench_topic_](ControllerManager& controller_manager) mutable {
    // TODO make sure that the controller is not running

    // 1- Configure the solver
    if (!dyn_reconf_config->setConfiguration(controller_config))
    {
      ROS_ERROR("Failed to reconfigure the cartesian configuration");
      return false;
    }

    // 2- Configure the cartesian controller PD Gains
    for (std::size_t i = 0; i < dyn_reconf_gains.size(); ++i)
    {
      if (!dyn_reconf_gains[i]->setConfiguration(pd_gains[i]))
      {
        ROS_ERROR("Failed to reconfigure the cartesian configuration Spatial PDGains");
        return false;
      }
    }

    // 3- Configure the end-effector transform offset
    if (!dyn_reconf_offset_pose->setConfiguration(spatial_pose_config))
    {
      ROS_ERROR("Failed to reconfigure the cartesian configuration end effecotr transform offset");
      return false;
    }

    // 4- Tare the FT Sensor
    robotiq_ft_sensor::sensor_accessor req;
    robotiq_ft_sensor::sensor_accessor resp;
    req.request.command_id = req.request.COMMAND_SET_ZERO;

    if (!service_client_ft_sensor->call(req) || !req.response.success)
    {
      ROS_ERROR("Failed to tare the ft sensor");
      return false;
    }

    // 5- Make sure FTS has been zeroed and consumed by the controller ?
    ros::Duration(0.2).sleep();

    // 6- Tare the controller gravity compensation
    std_srvs::Trigger trigger;
    if (!service_client_ctrl_tare_gravity->call(trigger) || !trigger.response.success)
    {
      ROS_ERROR("Failed to tare the gravity compensation from controller");
      return false;
    }

    // 7- Run the force controller
    if (!controller_manager.startController(controller_name))
      return false;

    // 8- Start feedback before sending goal
    task_space_feedback::StartFeedback start_feedback_msg;
    start_feedback_msg.request.wrench_topic = ctrl_feedback_sensor_wrench_topic;

    if (!service_client_start_feedback->call(start_feedback_msg) || !start_feedback_msg.response.success)
    {
      ROS_ERROR("Failed to start the feedback server '%s'", start_feedback_msg.response.message.c_str());
      return false;
    }

    // 9- Send target wrench
    target_wrench.header.stamp = ros::Time::now();
    publish_target_wrench->publish(target_wrench);

    // 10- Wait until target wrench is reached/timeout
    double elapsed_time = 0;
    double timeout = 15;
    double duration = 0.001;
    double current_time = ros::Time::now().toSec();

    bool success = false;
    task_space_feedback::GetWrenchFeedback wrench_feedback_msg;
    while (elapsed_time < timeout)
    {
      if (service_client_wrench_feedback->call(wrench_feedback_msg) && wrench_feedback_msg.response.success)
      {
        bool rc = true;
        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.x,
                                      -target_wrench.wrench.force.x);
        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.y,
                                      -target_wrench.wrench.force.y);
        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.z,
                                      -target_wrench.wrench.force.z);

        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.x,
                                      -target_wrench.wrench.torque.x);
        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.y,
                                      -target_wrench.wrench.torque.y);
        rc &= isTargetWrenchedReached(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.z,
                                      -target_wrench.wrench.torque.z);
        if (rc)
        {
          success = true;
          break;
        }
      }
      else
      {
        // Don't stop, it might take some time before a feedback is available
        ROS_WARN("Failed to get wrench feedback '%s'", wrench_feedback_msg.response.message.c_str());
      }

      ros::Duration(duration).sleep();

      elapsed_time = ros::Time::now().toSec() - current_time;
    }

    if (!success)
    {
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.x,
                                   -target_wrench.wrench.force.x);
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.y,
                                   -target_wrench.wrench.force.y);
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.force.z,
                                   -target_wrench.wrench.force.z);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.x,
                                    -target_wrench.wrench.torque.x);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.y,
                                    -target_wrench.wrench.torque.y);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.z,
                                    -target_wrench.wrench.torque.z);

      return false;
    }

    // 11- Stop feedback
    std_srvs::Trigger stop_feedback_trigger_msg;
    if (!service_client_stop_feedback->call(stop_feedback_trigger_msg) || !stop_feedback_trigger_msg.response.success)
    {
      ROS_ERROR("Failed to stop the feedback server '%s'", stop_feedback_trigger_msg.response.message.c_str());
      return false;
    }

    return true;
  };
}

FziStopCartesianForceController::FziStopCartesianForceController(const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
}

ExecuteTaskCallback FziStopCartesianForceController::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  /**
   * Create Callback
   */
  return [&controller_name = controller_name_](ControllerManager& controller_manager) {
    // stop force controller
    if (!controller_manager.stopController(controller_name))
      return false;

    return true;
  };
}

}  // namespace controllers
