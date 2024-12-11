#include <mimik/task_execution/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

#include <task_space_feedback/StartFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

#include <cartesian_controller_base/SetKinematicChainOffsets.h>

#include <eigen_conversions/eigen_kdl.h>

namespace mimik {
namespace task_execution {
namespace fzi_cartesian_controllers {

StartForceController::StartForceController(ros::NodeHandle& nh, const std::string& controller_name)

  : controller_name_(controller_name), ControllerBase()
{
  std::string ctrl_signal_tare_gravity_topic = "/" + controller_name_ + "/signal_taring";
  std::string ctrl_signal_set_chain_offsets_topic = "/" + controller_name_ + "/signal_chain_offsets";
  std::string ctrl_solver_topic = "/" + controller_name_ + "/solver";

  std::array<std::string, CARTESIAN_SPACE_DIMENSIONS> ctrl_cartesian_gains;
  // static_assert(sizeof(dyn_reconf_ctrl_cartesian_gains_) == sizeof(ctrl_cartesian_gains), "sizes do not match");
  ctrl_cartesian_gains[0] = "/" + controller_name_ + "/pd_gains/trans_x";
  ctrl_cartesian_gains[1] = "/" + controller_name_ + "/pd_gains/trans_y";
  ctrl_cartesian_gains[2] = "/" + controller_name_ + "/pd_gains/trans_z";
  ctrl_cartesian_gains[3] = "/" + controller_name_ + "/pd_gains/rot_x";
  ctrl_cartesian_gains[4] = "/" + controller_name_ + "/pd_gains/rot_y";
  ctrl_cartesian_gains[5] = "/" + controller_name_ + "/pd_gains/rot_z";

  service_client_controller_tare_gravity_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(ctrl_signal_tare_gravity_topic));

  service_client_controller_set_chain_offsets_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<cartesian_controller_base::SetKinematicChainOffsets>(ctrl_signal_set_chain_offsets_topic));

  dyn_reconf_ctrl_config_ =
      std::make_shared<dynamic_reconfigure::Client<cartesian_controller_base::CartesianControllerConfig>>(
          ctrl_solver_topic);

  for (std::size_t i = 0; i < dyn_reconf_ctrl_cartesian_gains_.size(); ++i)
  {
    dyn_reconf_ctrl_cartesian_gains_[i] =
        std::make_shared<dynamic_reconfigure::Client<cartesian_controller_base::PDGainsConfig>>(ctrl_cartesian_gains[i]);
  }
}

bool StartForceController::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                               planning_scene::PlanningSceneConstPtr planning_scene,
                               ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  cartesian_controller_base::CartesianControllerConfig controller_config;
  std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS> pd_gains;
  cartesian_controller_base::SetKinematicChainOffsets chain_offsets;
  bool success = true;

  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::fzi_cartesian_controllers::CARTESIAN_CONTROLLER_CONFIG, controller_config);
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);

  // Spatial Pose can be added through a callback or the property map
  task_builder::fzi_cartesian_controllers::SetKinematicChainOffsetsCallback callback;
  task_builder::getPropertyValueReverse(properties, task_builder::property_name::CONTROLLER_CALLBACK, callback);

  if (callback)
    success &= callback(planning_scene, chain_offsets.request);
  else
    success &= task_builder::getPropertyValueReverse(
        properties, task_builder::fzi_cartesian_controllers::SET_KINEMATIC_CHAIN_OFFSETS_REQUEST, chain_offsets.request);

  if (!success)
    return false;

  ROS_WARN_STREAM(chain_offsets.request);

  /**
   * Create Callback
   */
  // return [&service_client_ctrl_tare_gravity = service_client_controller_tare_gravity_,                  //
  //         &service_client_controller_set_chain_offsets = service_client_controller_set_chain_offsets_,  //
  //         &dyn_reconf_config = dyn_reconf_ctrl_config_,                                                 //
  //         &dyn_reconf_gains = dyn_reconf_ctrl_cartesian_gains_,                                         //
  //         &controller_name = controller_name_,                                                          //
  //         controller_config, pd_gains, chain_offsets,
  //         scene = solution.scene](ControllerManager& controller_manager) mutable {
  // TODO make sure that the controller is not running

  // 1- Configure the solver
  if (!dyn_reconf_ctrl_config_->setConfiguration(controller_config))
  {
    ROS_ERROR("Failed to reconfigure the cartesian configuration");
    return false;
  }

  // 2- Configure the cartesian controller PD Gains
  for (std::size_t i = 0; i < dyn_reconf_ctrl_cartesian_gains_.size(); ++i)
  {
    if (!dyn_reconf_ctrl_cartesian_gains_[i]->setConfiguration(pd_gains[i]))
    {
      ROS_ERROR("Failed to reconfigure the cartesian configuration Spatial PDGains");
      return false;
    }
  }

  // 3- Configure the kinematic chains offsets
  if (!service_client_controller_set_chain_offsets_->call(chain_offsets) || !chain_offsets.response.success)
  {
    ROS_ERROR("Failed to apply the kinematic chain offsets");
    return false;
  }

  // 4- Tare the controller gravity compensation
  std_srvs::Trigger trigger;
  if (!service_client_controller_tare_gravity_->call(trigger) || !trigger.response.success)
  {
    ROS_ERROR("Failed to tare the gravity compensation from controller");
    return false;
  }

  // 5- Run the force controller
  if (!controller_manager.startController(controller_name_))
    return false;

  return true;
}

SendWrench::SendWrench(ros::NodeHandle& nh, const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
  std::string wrench_topic_name = "/" + controller_name_ + "/target_wrench";

  publisher_target_wrench_ =
      std::make_shared<ros::Publisher>(nh.advertise<geometry_msgs::WrenchStamped>(wrench_topic_name, 1));
}

bool SendWrench::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                     planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */
  geometry_msgs::WrenchStamped target_wrench;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::fzi_cartesian_controllers::TARGET_WRENCH_CONFIG, target_wrench);
  if (!success)
    return false;

  /**
   * Create Callback
   */
  target_wrench.header.stamp = ros::Time::now();
  publisher_target_wrench_->publish(target_wrench);

  return true;
}

StopForceController::StopForceController(const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
}

bool StopForceController::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                              planning_scene::PlanningSceneConstPtr planning_scene,
                              ControllerManager& controller_manager)
{
  /**
   * Prepare Parameters
   */

  /**
   * Create Callback
   */
  // stop force controller
  if (!controller_manager.stopController(controller_name_))
    return false;

  return true;
}

}  // namespace fzi_cartesian_controllers
}  // namespace task_execution
}  // namespace mimik
