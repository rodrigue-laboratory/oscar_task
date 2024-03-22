#include <mimik_task_space/controllers/robot/fzi_cartesian_controllers.h>

#include <mimik_task_space/mtc/fzi_cartesian_controllers.h>
#include <mimik_task_space/mtc/property_helper.h>

namespace controllers {

FziExecuteCartesianForceController::FziExecuteCartesianForceController(ros::NodeHandle& nh,
                                                                       const std::string& controller_name,
                                                                       const std::string& ft_sensor_server_name)
  : controller_name_(controller_name), ft_sensor_server_name_(ft_sensor_server_name), ControllerBase()
{
  std::string ctrl_signal_taring_topic = "/" + controller_name_ + "/signal_taring";
  std::string ctrl_solver_topic = "/" + controller_name_ + "/solver";
  std::string ctrl_end_effector_transform_offset_topic = "/" + controller_name_ + "/end_effector_transform_offset";

  std::array<std::string, 6> ctrl_cartesian_gains;
  ctrl_cartesian_gains[0] = "/" + controller_name_ + "/pd_gains/trans_x";
  ctrl_cartesian_gains[1] = "/" + controller_name_ + "/pd_gains/trans_y";
  ctrl_cartesian_gains[2] = "/" + controller_name_ + "/pd_gains/trans_z";
  ctrl_cartesian_gains[3] = "/" + controller_name_ + "/pd_gains/rot_x";
  ctrl_cartesian_gains[4] = "/" + controller_name_ + "/pd_gains/rot_y";
  ctrl_cartesian_gains[5] = "/" + controller_name_ + "/pd_gains/rot_z";

  service_client_ft_sensor_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<robotiq_ft_sensor::sensor_accessor>(ft_sensor_server_name_));

  service_client_controller_taring_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(ctrl_signal_taring_topic));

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

  std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;

  if (!mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::fzi_cartesian_controllers::CARTESIAN_PD_GAINS,
                             pd_gains))
    return nullptr;

  // pmap.set(mtc::property_name::CONTROLLER_NAME, controller_name);
  // pmap.set(mtc::property_name::fzi_cartesian_controllers::CARTESIAN_PD_GAINS, pd_gains);

  // std::array<cartesian_controller_base::PDGainsConfig, 6> pd_gains;
  // convertCartesianPDGains(cartesian_pd, pd_gains);

  // pmap.set("controller_name", controller_name);
  // pmap.set("controller_pd_gains_config", pd_gains);
  // pmap.set("controller_config", controller_config);
  // pmap.set("controller_spatial_pose_config", spatial_pose_config);
  // pmap.set("controller_target_wrench", target_wrench);

  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal action_goal;
  action_goal.solution.task_id = solution.task_id;
  action_goal.solution.start_scene = solution.scene_msg;
  action_goal.solution.sub_trajectory.push_back(solution.sub_trajectory_msg);

  /**
   * Create Callback
   */
  return [](ControllerManager& controller_manager) { return true; };
}

}  // namespace controllers
