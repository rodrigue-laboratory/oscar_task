#include <mimik/task_execution/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

#include <task_space_feedback/StartFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

#include <tf2_eigen/tf2_eigen.h>

namespace mimik {
namespace task_execution {
namespace fzi_cartesian_controllers {

void convertCartesianPDGains(const mimik_task_msgs::CartesianPDGains& pd_gains_msg,
                             std::array<cartesian_controller_base::PDGainsConfig, 6>& pd_gains)
{
  pd_gains[0].p = pd_gains_msg.trans_x.p;
  pd_gains[0].d = pd_gains_msg.trans_x.d;
  pd_gains[1].p = pd_gains_msg.trans_y.p;
  pd_gains[1].d = pd_gains_msg.trans_y.d;
  pd_gains[2].p = pd_gains_msg.trans_z.p;
  pd_gains[2].d = pd_gains_msg.trans_z.d;

  pd_gains[3].p = pd_gains_msg.rot_x.p;
  pd_gains[3].d = pd_gains_msg.rot_x.d;
  pd_gains[4].p = pd_gains_msg.rot_y.p;
  pd_gains[4].d = pd_gains_msg.rot_y.d;
  pd_gains[5].p = pd_gains_msg.rot_z.p;
  pd_gains[5].d = pd_gains_msg.rot_z.d;
}

bool createKinematicChainOffsetsRequest(const std::string& offset_base_name, const std::string& base_link,
                                        const std::string& eef_link, const std::string& eef_offset_name,
                                        const Eigen::Isometry3d& offset_base, const Eigen::Isometry3d& eef_offset,
                                        planning_scene::PlanningSceneConstPtr scene,
                                        cartesian_controller_base::SetKinematicChainOffsetsRequest& request)
{
  // Fill pre chain segment
  if (!offset_base_name.empty())
  {
    if (!scene->knowsFrameTransform(base_link))
    {
      ROS_ERROR("base_link not known in the PlanningScene");
      return false;
    }
    if (!scene->knowsFrameTransform(offset_base_name))
    {
      ROS_ERROR("new_base_link not known in the PlanningScene");
      return false;
    }

    ROS_WARN_STREAM("base_link = " << base_link);
    ROS_WARN_STREAM("new_base_link = " << offset_base_name);

    auto& global_to_base = scene->getFrameTransform(base_link);
    auto& global_to_new_base = scene->getFrameTransform(offset_base_name) * offset_base;
    auto new_base_to_base = global_to_new_base.inverse() * global_to_base;
    // auto new_base_to_base = global_to_root.inverse() * global_to_new_base;
    // new_base_to_root = new_base_to_root.inverse();

    // Update request
    request.pre_robot_chain_offset.header.frame_id = "new base";

    request.pre_robot_chain_offset.pose = tf2::toMsg(new_base_to_base);
    // tf::poseEigenToMsg(, request.pre_robot_chain_offset.pose);
  }

  // Fill post chain segment
  if (!eef_offset_name.empty())
  {
    if (!scene->knowsFrameTransform(eef_link) || !scene->knowsFrameTransform(eef_offset_name))
    {
      ROS_ERROR("eef_link or eef_offset not known in the PlanningScene");
      return false;
    }

    auto& global_to_eef = scene->getFrameTransform(eef_link);
    auto& global_to_eef_offset = scene->getFrameTransform(eef_offset_name) * eef_offset;

    auto eef_to_eef_offset = global_to_eef.inverse() * global_to_eef_offset;

    // Update request
    request.post_robot_chain_offset.header.frame_id = eef_offset_name;
    request.post_robot_chain_offset.pose = tf2::toMsg(eef_to_eef_offset);
  }

  return true;
};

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

bool StartForceController::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                             planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  using namespace task_builder;
  using namespace task_builder::fzi_cartesian_controllers;

  auto& properties = sub_trajectory.info.properties;
  Parameters params;
  std::string offset_base_name;
  std::string base_link;
  std::string eef_link;
  std::string eef_offset_name;
  geometry_msgs::Pose offset_base_msg;
  geometry_msgs::Pose eef_offset_msg;
  mimik_task_msgs::CartesianPDGains pd_gains_msg;
  mimik_task_msgs::FziCartesianControllerConfig fzi_controller_config;

  bool success = true;
  success &= getPropertyValueReverse(properties, CARTESIAN_CONTROLLER_CONFIG, fzi_controller_config);
  params.controller_config.error_scale = fzi_controller_config.error_scale;
  params.controller_config.iterations = fzi_controller_config.iterations;
  params.controller_config.publish_state_feedback = fzi_controller_config.publish_state_feedback;

  success &= getPropertyValueReverse(properties, CARTESIAN_PD_GAINS, pd_gains_msg);
  convertCartesianPDGains(pd_gains_msg, params.pd_gains);

  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_OFFSET_BASE_NAME, offset_base_name);
  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_BASE_LINK, base_link);
  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_EEF_LINK, eef_link);
  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_EEF_OFFSET_NAME, eef_offset_name);
  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_OFFSET_BASE, offset_base_msg);
  success &= getPropertyValueReverse(properties, KINEMATIC_CHAIN_EEF_OFFSET, eef_offset_msg);

  Eigen::Isometry3d offset_base;
  Eigen::Isometry3d eef_offset;
  tf2::fromMsg(offset_base_msg, offset_base);
  tf2::fromMsg(eef_offset_msg, eef_offset);

  success &= createKinematicChainOffsetsRequest(offset_base_name,  //
                                                base_link,         //
                                                eef_link,          //
                                                eef_offset_name,   //
                                                offset_base,       //
                                                eef_offset,        //
                                                planning_scene,    //
                                                params.chain_offsets_request);

  if (!success)
    return false;

  any_params = std::move(params);

  return true;
}

bool StartForceController::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  const auto& params = std::any_cast<const Parameters&>(any_params);
  return run(params.controller_config, params.pd_gains, params.chain_offsets_request, controller_manager);
}

bool StartForceController::run(
    const cartesian_controller_base::CartesianControllerConfig& controller_config,
    const std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS>& pd_gains,
    const cartesian_controller_base::SetKinematicChainOffsetsRequest& chain_offsets_request,
    ControllerManager& controller_manager)
{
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
  cartesian_controller_base::SetKinematicChainOffsetsResponse chain_offsets_response;
  if (!service_client_controller_set_chain_offsets_->call(chain_offsets_request, chain_offsets_response) ||
      !chain_offsets_response.success)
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

bool SendWrench::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                   planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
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

  any_params = std::move(target_wrench);

  return true;
}

bool SendWrench::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  geometry_msgs::WrenchStamped wrench = std::any_cast<geometry_msgs::WrenchStamped>(any_params);
  wrench.header.stamp = ros::Time::now();

  return run(wrench);
}

bool SendWrench::run(const geometry_msgs::WrenchStamped& wrench)
{
  publisher_target_wrench_->publish(wrench);

  return true;
}

StopForceController::StopForceController(const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
}

bool StopForceController::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                            planning_scene::PlanningSceneConstPtr planning_scene, std::any& parameters)
{
  // no parameters
  return true;
}

bool StopForceController::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  return run(controller_manager);
}

bool StopForceController::run(ControllerManager& controller_manager)
{
  // stop force controller
  if (!controller_manager.stopController(controller_name_))
    return false;

  return true;
}

}  // namespace fzi_cartesian_controllers
}  // namespace task_execution
}  // namespace mimik
