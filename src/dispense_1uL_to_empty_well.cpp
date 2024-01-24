/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2021, Captain Yoshi
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Captain Yoshi
   Desc: Task for dispensing 1uL of liquid to the bottom of an empty well using the `CartesianForceController` from FZI
*/

#include <ros/ros.h>

#include <robotiq_ft_sensor/sensor_accessor.h>
#include <std_srvs/Trigger.h>
#include <controller_manager_msgs/SwitchController.h>
#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <cartesian_controller_base/PDGainsConfig.h>
#include <cartesian_controller_base/SpatialPoseConfig.h>
#include <geometry_msgs/WrenchStamped.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/client.h>

#include <actionlib/client/simple_action_client.h>
#include <actionlib/client/terminal_state.h>
#include <ros_robotic_tools/PipetteCommandAction.h>
#include <ros_robotic_tools/PipetteCommand.h>

#include <task_space_feedback/StartFeedback.h>
#include <std_srvs/Trigger.h>
#include <task_space_feedback/GetWrenchFeedback.h>

typedef cartesian_controller_base::CartesianControllerConfig ControllerConfig;
typedef cartesian_controller_base::PDGainsConfig PDGainsConfig;
typedef cartesian_controller_base::SpatialPoseConfig SpatialPoseConfig;

bool validate_pipette_action(actionlib::SimpleActionClient<ros_robotic_tools::PipetteCommandAction>& ac, double timeout)
{
  // wait for the action to return
  if (ac.waitForResult(ros::Duration(timeout)))
  {
    actionlib::SimpleClientGoalState state = ac.getState();

    if (state.state_ == state.SUCCEEDED)
    {
      ROS_INFO("Action Succeeded");
      return true;
    }
    else
    {
      ROS_ERROR("Action finished: %s", state.toString().c_str());
      return false;
    }
  }
  else
  {
    ROS_ERROR("Action did not finish before the time out.");
    return false;
  }

  return true;
}

void reconfigureCallback(ControllerConfig& config, uint32_t level)
{
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "dispense_to_empty_well");
  ros::AsyncSpinner spinner(1);
  spinner.start();

  ros::NodeHandle nh;

  // initialization
  std::string cartesian_ctrl_name = "pipette_my_cartesian_force_controller";
  std::string ctrl_signal_taring_topic = "/" + cartesian_ctrl_name + "/signal_taring";
  std::string ctrl_solver_topic = "/" + cartesian_ctrl_name + "/solver";
  std::string ctrl_pd_trans_x_topic = "/" + cartesian_ctrl_name + "/pd_gains/trans_x";
  std::string ctrl_pd_trans_y_topic = "/" + cartesian_ctrl_name + "/pd_gains/trans_y";
  std::string ctrl_pd_trans_z_topic = "/" + cartesian_ctrl_name + "/pd_gains/trans_z";
  std::string ctrl_pd_rot_x_topic = "/" + cartesian_ctrl_name + "/pd_gains/rot_x";
  std::string ctrl_pd_rot_y_topic = "/" + cartesian_ctrl_name + "/pd_gains/rot_y";
  std::string ctrl_pd_rot_z_topic = "/" + cartesian_ctrl_name + "/pd_gains/rot_z";
  std::string ctrl_target_wrench_topic = "/" + cartesian_ctrl_name + "/target_wrench";
  std::string ctrl_end_effector_transform_offset_topic = "/" + cartesian_ctrl_name + "/end_effector_transform_offset";

  std::string ctrl_feedback_pose_topic = "/" + cartesian_ctrl_name + "/current_pose";
  std::string ctrl_feedback_twist_topic = "/" + cartesian_ctrl_name + "/current_twist";
  std::string ctrl_feedback_sensor_wrench_topic = "/" + cartesian_ctrl_name + "/current_sensor_wrench";

  // services
  ros::ServiceClient sensor_client =
      nh.serviceClient<robotiq_ft_sensor::sensor_accessor>("/robotiq_ft_sensor/robotiq_ft_sensor_acc");

  ros::ServiceClient controller_client = nh.serviceClient<std_srvs::Trigger>(ctrl_signal_taring_topic);

  ros::ServiceClient ctrl_manager_client =
      nh.serviceClient<controller_manager_msgs::SwitchController>("/controller_manager/switch_controller");

  ros::ServiceClient start_feedback_client =
      nh.serviceClient<task_space_feedback::StartFeedback>("/task_space_feedback_server/start_feedback");

  ros::ServiceClient stop_feedback_client =
      nh.serviceClient<std_srvs::Trigger>("/task_space_feedback_server/stop_feedback");

  ros::ServiceClient get_wrench_feedback_client =
      nh.serviceClient<task_space_feedback::GetWrenchFeedback>("/task_space_feedback_server/get_wrench_feedback");

  // publisher
  ros::Publisher ctrl_wrench_pub = nh.advertise<geometry_msgs::WrenchStamped>(ctrl_target_wrench_topic, 1);

  // dynamic reconfigure
  dynamic_reconfigure::Client<ControllerConfig> dyn_reconf_ctrl_client(ctrl_solver_topic);

  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_trans_x_client(ctrl_pd_trans_x_topic);
  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_trans_y_client(ctrl_pd_trans_y_topic);
  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_trans_z_client(ctrl_pd_trans_z_topic);
  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_rot_x_client(ctrl_pd_rot_x_topic);
  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_rot_y_client(ctrl_pd_rot_y_topic);
  dynamic_reconfigure::Client<PDGainsConfig> dyn_reconf_ctrl_pd_rot_z_client(ctrl_pd_rot_z_topic);

  dynamic_reconfigure::Client<SpatialPoseConfig> dyn_reconf_ctrl_offset_pose_client(
      ctrl_end_effector_transform_offset_topic);

  // Action client
  actionlib::SimpleActionClient<ros_robotic_tools::PipetteCommandAction> pipette_ac("/robotic_tools/pipette", true);

  // Task Space Feedback

  bool client_exists = true;
  client_exists &= sensor_client.waitForExistence(ros::Duration(1));
  client_exists &= controller_client.waitForExistence(ros::Duration(1));
  client_exists &= ctrl_manager_client.waitForExistence(ros::Duration(1));
  // client_exists &= pipette_ac.waitForServer(ros::Duration(1));

  if (!client_exists)
  {
    ROS_ERROR("One of the service client does not exists");
    return 0;
  }

  // 1- reconfigure the cartesian controller Solver
  ControllerConfig ctrl_dyn_config;
  ctrl_dyn_config.error_scale = 0.4;
  ctrl_dyn_config.iterations = 5;
  ctrl_dyn_config.publish_state_feedback = true;

  if (!dyn_reconf_ctrl_client.setConfiguration(ctrl_dyn_config))
  {
    ROS_ERROR("Failed to reconfigure the cartesian configuration");
    return 0;
  }

  // 1- reconfigure the cartesian controller PD Gains
  PDGainsConfig pd_trans_x_config, pd_trans_y_config, pd_trans_z_config;
  PDGainsConfig pd_rot_x_config, pd_rot_y_config, pd_rot_z_config;
  pd_trans_x_config.p = 0.01;
  pd_trans_y_config.p = 0.01;
  pd_trans_z_config.p = 0.025;
  pd_rot_x_config.p = 0.01;
  pd_rot_y_config.p = 0.01;
  pd_rot_z_config.p = 0.01;

  if (!dyn_reconf_ctrl_pd_trans_x_client.setConfiguration(pd_trans_x_config) ||
      !dyn_reconf_ctrl_pd_trans_y_client.setConfiguration(pd_trans_y_config) ||
      !dyn_reconf_ctrl_pd_trans_z_client.setConfiguration(pd_trans_z_config) ||
      !dyn_reconf_ctrl_pd_rot_x_client.setConfiguration(pd_rot_x_config) ||
      !dyn_reconf_ctrl_pd_rot_y_client.setConfiguration(pd_rot_y_config) ||
      !dyn_reconf_ctrl_pd_rot_z_client.setConfiguration(pd_rot_z_config))
  {
    ROS_ERROR("Failed to reconfigure the cartesian configuration Spatial PDGains");
    return 0;
  }

  // 1- Reconfigure cartesian force controller: End-effector transform offset
  SpatialPoseConfig pose_config;
  pose_config.px = 0.045;  // tip bottom
  pose_config.py = 0;
  pose_config.pz = 0;
  pose_config.qx = 0;
  pose_config.qy = 0;
  pose_config.qz = 0;
  pose_config.qw = 1.0;

  if (!dyn_reconf_ctrl_offset_pose_client.setConfiguration(pose_config))
  {
    ROS_ERROR("Failed to reconfigure the cartesian configuration end effecotr transform offset");
    return 0;
  }

  // 2- Zero the FTS
  robotiq_ft_sensor::sensor_accessor req;
  robotiq_ft_sensor::sensor_accessor resp;
  req.request.command_id = req.request.COMMAND_SET_ZERO;

  if (!sensor_client.call(req) || !req.response.success)
  {
    ROS_ERROR("Failed to zero sensor");
    return 0;
  }

  // 3- Make sure FTS has been zeroed and consumed by the controller ?
  ros::Duration(0.3).sleep();

  // 4- Tare gravity compensation from force controller
  std_srvs::Trigger trigger;
  if (!controller_client.call(trigger) || !trigger.response.success)
  {
    ROS_ERROR("Failed to tare signal from controller");
    return 0;
  }

  // 5- Start the force controller
  controller_manager_msgs::SwitchController switch_ctrl;
  switch_ctrl.request.start_controllers = { cartesian_ctrl_name };
  switch_ctrl.request.timeout = 1.0;
  switch_ctrl.request.strictness = switch_ctrl.request.STRICT;

  if (!ctrl_manager_client.call(switch_ctrl) || !switch_ctrl.response.ok)
  {
    ROS_ERROR("Failed to start the controller '%s'", switch_ctrl.request.stop_controllers[0].c_str());
    return 0;
  }

  // Start feedback computation before sending the goal
  task_space_feedback::StartFeedback start_feedback;
  start_feedback.request.wrench_topic = ctrl_feedback_sensor_wrench_topic;

  if (!start_feedback_client.call(start_feedback) || !start_feedback.response.success)
  {
    ROS_ERROR("Failed to start the feedback server '%s'", start_feedback.response.message.c_str());
    return 0;
  }

  // 6- Touch the bottom of the well
  geometry_msgs::WrenchStamped target_wrench;
  target_wrench.header.stamp = ros::Time::now();

  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = -5.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);

  ros::Duration(10.0).sleep();

  // Wait till wrench target has been reached or timedout
  double current_time = ros::Time::now().toSec();
  double elapsed_time = 0;
  double timeout = 15;

  bool success = false;
  task_space_feedback::GetWrenchFeedback get_wrench_feedback;
  while (elapsed_time < timeout)
  {
    if (get_wrench_feedback_client.call(get_wrench_feedback) && get_wrench_feedback.response.success)
    {
      if (get_wrench_feedback.response.wrench_feedback.max.wrench.force.z >= -target_wrench.wrench.force.z)
      {
        success = true;
        break;
      }
    }

    ros::Duration(0.001).sleep();

    elapsed_time = ros::Time::now().toSec() - current_time;
  }

  if (!success)
  {
    ROS_ERROR("Failed to apply %f Newtons to target, max forced applied was %f", target_wrench.wrench.force.z,
              get_wrench_feedback.response.wrench_feedback.max.wrench.force.z);
    return 0;
  }

  // 7- Dispense
  ros_robotic_tools::PipetteCommandGoal goal;
  goal.command.action = goal.command.ACTION_MOVE_TO_2ND_STOP;
  goal.command.volume = 0;  // 50 uL
  goal.command.velocity = 0.002;
  pipette_ac.sendGoal(goal);

  validate_pipette_action(pipette_ac, 10);

  // 8- Stop
  target_wrench.header.stamp = ros::Time::now();
  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = 0.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);
  ros::Duration(1.0).sleep();

  // 9- Move upward
  target_wrench.header.stamp = ros::Time::now();
  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = 7.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);
  ros::Duration(5.0).sleep();

  // 10- Stop
  target_wrench.header.stamp = ros::Time::now();
  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = 0.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);

  // 11- Stop Controller
  switch_ctrl.request.start_controllers = {};
  switch_ctrl.request.stop_controllers = { cartesian_ctrl_name };
  switch_ctrl.request.timeout = 1.0;
  switch_ctrl.request.strictness = switch_ctrl.request.STRICT;

  if (!ctrl_manager_client.call(switch_ctrl) || !switch_ctrl.response.ok)
  {
    ROS_ERROR("Failed to stop the controller '%s'", switch_ctrl.request.stop_controllers[0].c_str());
    return 0;
  }

  ROS_INFO("Waiting for shutdown");
  ros::waitForShutdown();
}
