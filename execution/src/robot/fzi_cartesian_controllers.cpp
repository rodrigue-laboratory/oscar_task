#include <mimik/task_execution/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <mimik/task_builder/property_helper.h>
#include <mimik/task_builder/property_names.h>

#include <task_space_feedback/StartFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

#include <eigen_conversions/eigen_kdl.h>

namespace mimik {
namespace task_execution {
namespace fzi_cartesian_controllers {

namespace {

bool changePDGainsFrame(planning_scene::PlanningScenePtr scene, const std::string& frame_id,
                        std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS>& pd_gains)
{
  if (!scene->knowsFrameTransform(frame_id))
  {
    ROS_ERROR_STREAM("Frame " << frame_id << " is not known to planning scene");
    return false;
  }

  auto& root_link_name = scene->getRobotModel()->getRootLinkName();

  if (root_link_name.empty())
  {
    ROS_ERROR("Cannot find root link from the robot model");
    return false;
  }

  if (!scene->knowsFrameTransform(root_link_name))
  {
    ROS_ERROR_STREAM("Frame " << root_link_name << " is not known to planning scene");
    return false;
  }

  auto& global_to_root = scene->getFrameTransform(root_link_name);
  auto& global_to_frame = scene->getFrameTransform(frame_id);

  auto root_to_frame = global_to_root.inverse() * global_to_frame;

  KDL::Frame kdl_frame;

  tf::transformEigenToKDL(root_to_frame, kdl_frame);

  typedef Eigen::Matrix<double, 6, 1> Vector6D;

  // treat gains as a wrench
  KDL::Wrench wrench_kdl;
  for (int i = 0; i < 6; ++i)
  {
    wrench_kdl(i) = pd_gains[i].p;
  }

  // rotate gains to target frame
  auto new_p_gains = kdl_frame.M * wrench_kdl;

  for (int i = 0; i < 6; ++i)
  {
    wrench_kdl(i) = pd_gains[i].d;
  }

  auto new_d_gains = kdl_frame.M * wrench_kdl;

  for (int i = 0; i < 6; ++i)
  {
    // convert to positive gains
    pd_gains[i].p = std::abs(new_p_gains(i));
    pd_gains[i].d = std::abs(new_d_gains(i));
  }

  return true;
}

}  // namespace

StartForceController::StartForceController(ros::NodeHandle& nh, const std::string& controller_name)

  : controller_name_(controller_name), ControllerBase()
{
  std::string ctrl_signal_tare_gravity_topic = "/" + controller_name_ + "/signal_taring";
  std::string ctrl_solver_topic = "/" + controller_name_ + "/solver";
  std::string ctrl_end_effector_transform_offset_topic = "/" + controller_name_ + "/end_effector_offset";
  std::string ctrl_target_wrench_topic = "/" + controller_name_ + "/target_wrench";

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

ControllerCallback StartForceController::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  cartesian_controller_base::CartesianControllerConfig controller_config;
  std::array<cartesian_controller_base::PDGainsConfig, CARTESIAN_SPACE_DIMENSIONS> pd_gains;
  cartesian_controller_base::SpatialPoseConfig spatial_pose_config;
  std::string cartesian_gains_frame_id;
  bool success = true;

  success &= task_builder::getPropertyValue(
      *solution.stage_ptr, task_builder::fzi_cartesian_controllers::CARTESIAN_CONTROLLER_CONFIG, controller_config);
  success &= task_builder::getPropertyValue(*solution.stage_ptr,
                                            task_builder::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);
  success &= task_builder::getPropertyValue(*solution.stage_ptr,
                                            task_builder::fzi_cartesian_controllers::CARTESIAN_PD_GAINS_FRAME_ID,
                                            cartesian_gains_frame_id);

  // Spatial Pose can be added through a callback or the property map
  task_builder::fzi_cartesian_controllers::SpatialPoseConfigCallback callback;
  task_builder::getPropertyValue(*solution.stage_ptr, task_builder::property_name::CONTROLLER_CALLBACK, callback);

  if (callback)
    success &= callback(solution.scene, spatial_pose_config);
  else
    success &= task_builder::getPropertyValue(
        *solution.stage_ptr, task_builder::fzi_cartesian_controllers::SPATIAL_POSE_CONFIG_CONFIG, spatial_pose_config);

  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client_ctrl_tare_gravity = service_client_controller_tare_gravity_,  //
          &dyn_reconf_config = dyn_reconf_ctrl_config_,                                 //
          &dyn_reconf_gains = dyn_reconf_ctrl_cartesian_gains_,                         //
          &dyn_reconf_offset_pose = dyn_reconf_ctrl_offset_pose_,                       //
          &controller_name = controller_name_,                                          //
          controller_config, pd_gains, spatial_pose_config, cartesian_gains_frame_id = cartesian_gains_frame_id,
          scene = solution.scene](ControllerManager& controller_manager) mutable {
    // TODO make sure that the controller is not running

    // 1- Configure the solver
    if (!dyn_reconf_config->setConfiguration(controller_config))
    {
      ROS_ERROR("Failed to reconfigure the cartesian configuration");
      return false;
    }

    // 2- Configure the cartesian controller PD Gains
    if (!changePDGainsFrame(scene, cartesian_gains_frame_id, pd_gains))
      return false;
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

    // 4- Tare the controller gravity compensation
    std_srvs::Trigger trigger;
    if (!service_client_ctrl_tare_gravity->call(trigger) || !trigger.response.success)
    {
      ROS_ERROR("Failed to tare the gravity compensation from controller");
      return false;
    }

    // 5- Run the force controller
    if (!controller_manager.startController(controller_name))
      return false;

    return true;
  };
}

SendWrench::SendWrench(ros::NodeHandle& nh, const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
  std::string wrench_topic_name = "/" + controller_name_ + "/target_wrench";

  publisher_target_wrench_ =
      std::make_shared<ros::Publisher>(nh.advertise<geometry_msgs::WrenchStamped>(wrench_topic_name, 1));
}

ControllerCallback SendWrench::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  geometry_msgs::WrenchStamped target_wrench;

  bool success = true;

  success &= task_builder::getPropertyValue(
      *solution.stage_ptr, task_builder::fzi_cartesian_controllers::TARGET_WRENCH_CONFIG, target_wrench);
  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&publisher_target_wrench = publisher_target_wrench_,
          target_wrench = target_wrench](ControllerManager& controller_manager) mutable {
    target_wrench.header.stamp = ros::Time::now();
    publisher_target_wrench->publish(target_wrench);

    return true;
  };
}

StopForceController::StopForceController(const std::string& controller_name)
  : controller_name_(controller_name), ControllerBase()
{
}

ControllerCallback StopForceController::generateCallback(const SubTaskSolution& solution)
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

}  // namespace fzi_cartesian_controllers
}  // namespace task_execution
}  // namespace mimik
