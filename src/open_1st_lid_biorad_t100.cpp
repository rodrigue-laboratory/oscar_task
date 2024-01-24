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
   Desc: Task for opening the thermal cycler lid using the `CartesianForceController` from FZI
*/

#include <ros/ros.h>

#include <robotiq_ft_sensor/sensor_accessor.h>
#include <std_srvs/Trigger.h>
#include <controller_manager_msgs/SwitchController.h>
#include <cartesian_controller_base/CartesianControllerConfig.h>
#include <geometry_msgs/WrenchStamped.h>
#include <dynamic_reconfigure/Reconfigure.h>
#include <dynamic_reconfigure/client.h>

typedef cartesian_controller_base::CartesianControllerConfig ControllerConfig;

constexpr char CONTROLLER_TYPE_STR[] = "force";  // force or compliance controller
constexpr double ERROR_SCALE = 0.5;

void reconfigureCallback(ControllerConfig& config, uint32_t level)
{
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "open_lid_biorad_t100");
  ros::AsyncSpinner spinner(1);
  spinner.start();

  ros::NodeHandle nh;

  // initialization
  std::string cartesian_ctrl_name = "my_cartesian_" + std::string(CONTROLLER_TYPE_STR) + "_controller";
  std::string ctrl_signal_taring_topic = "/" + cartesian_ctrl_name + "/signal_taring";
  std::string ctrl_solver_topic = "/" + cartesian_ctrl_name + "/solver";
  std::string ctrl_target_wrench_topic = "/" + cartesian_ctrl_name + "/target_wrench";

  ros::ServiceClient sensor_client =
      nh.serviceClient<robotiq_ft_sensor::sensor_accessor>("/robotiq_ft_sensor/robotiq_ft_sensor_acc");
  ros::ServiceClient controller_client = nh.serviceClient<std_srvs::Trigger>(ctrl_signal_taring_topic);
  ros::ServiceClient ctrl_manager_client =
      nh.serviceClient<controller_manager_msgs::SwitchController>("/controller_manager/switch_controller");

  ros::Publisher ctrl_wrench_pub = nh.advertise<geometry_msgs::WrenchStamped>(ctrl_target_wrench_topic, 1);

  // dynamic reconfigure
  dynamic_reconfigure::Client<ControllerConfig> dyn_reconf_ctrl_client(ctrl_solver_topic);

  sensor_client.waitForExistence(ros::Duration(1));
  controller_client.waitForExistence(ros::Duration(1));
  ctrl_manager_client.waitForExistence(ros::Duration(1));

  // reconfigure the cartesian controller
  // ControllerConfig ctrl_dyn_config;
  // ctrl_dyn_config.error_scale = ERROR_SCALE;

  // if (!dyn_reconf_ctrl_client.setConfiguration(ctrl_dyn_config))
  // {
  //   ROS_ERROR("Failed to reconfigure the cartesian %s configuration", CONTROLLER_TYPE_STR);
  //   return 0;
  // }

  // reset fts
  robotiq_ft_sensor::sensor_accessor req;
  robotiq_ft_sensor::sensor_accessor resp;
  req.request.command_id = req.request.COMMAND_SET_ZERO;

  if (!sensor_client.call(req) || !req.response.success)
  {
    ROS_ERROR("Failed to reset sensor");
    return 0;
  }

  // Make sure FTS has been zeroed and consumed by the controller ?
  ros::Duration(0.1).sleep();

  // tare signal from force controller
  std_srvs::Trigger trigger;
  if (!controller_client.call(trigger) || !trigger.response.success)
  {
    ROS_ERROR("Failed to tare signal from %s controller", CONTROLLER_TYPE_STR);
    return 0;
  }

  // start force controller
  controller_manager_msgs::SwitchController switch_ctrl;
  switch_ctrl.request.start_controllers = { cartesian_ctrl_name };
  switch_ctrl.request.timeout = 1.0;
  switch_ctrl.request.strictness = switch_ctrl.request.STRICT;

  if (!ctrl_manager_client.call(switch_ctrl) || !switch_ctrl.response.ok)
  {
    ROS_ERROR("Failed to start the %s controller '%s'", CONTROLLER_TYPE_STR,
              switch_ctrl.request.stop_controllers[0].c_str());
    return 0;
  }

  ROS_INFO("Successfully started !");
  ros::Duration(1.0).sleep();

  // 1 - Force towards Y-axis thermocycler (underneath lid)
  geometry_msgs::WrenchStamped target_wrench;
  target_wrench.header.stamp = ros::Time::now();

  target_wrench.wrench.force.x = 2.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = 0.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);
  ros::Duration(2.0).sleep();

  // 2- Retract
  target_wrench.header.stamp = ros::Time::now();
  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 0.0;
  target_wrench.wrench.force.z = 0.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);
  ros::Duration(2.0).sleep();

  // 3- Open lid
  target_wrench.header.stamp = ros::Time::now();
  target_wrench.wrench.force.x = 0.0;
  target_wrench.wrench.force.y = 20.0;
  target_wrench.wrench.force.z = 0.0;

  target_wrench.wrench.torque.x = 0.0;
  target_wrench.wrench.torque.y = 0.0;
  target_wrench.wrench.torque.z = 0.0;

  ctrl_wrench_pub.publish(target_wrench);
  ros::Duration(1.5).sleep();

  // // move to the right
  // target_wrench.header.stamp = ros::Time::now();
  // target_wrench.wrench.force.x = 0.0;
  // target_wrench.wrench.force.y = 0.0;
  // target_wrench.wrench.force.z = 5.0;

  // target_wrench.wrench.torque.x = 0.0;
  // target_wrench.wrench.torque.y = 0.0;
  // target_wrench.wrench.torque.z = 0.0;

  // ctrl_wrench_pub.publish(target_wrench);
  // ros::Duration(2).sleep();

  // move forward
  // target_wrench.header.stamp = ros::Time::now();
  // target_wrench.wrench.force.x = 8.0;
  // target_wrench.wrench.force.y = 5.0;
  // target_wrench.wrench.force.z = 0.0;

  // target_wrench.wrench.torque.x = 0.0;
  // target_wrench.wrench.torque.y = 0.0;
  // target_wrench.wrench.torque.z = 0.0;

  // ctrl_wrench_pub.publish(target_wrench);
  // ros::Duration(5).sleep();

  // // 4- Stop
  // target_wrench.header.stamp = ros::Time::now();
  // target_wrench.wrench.force.x = 0.0;
  // target_wrench.wrench.force.y = 0.0;
  // target_wrench.wrench.force.z = 0.0;

  // target_wrench.wrench.torque.x = 0.0;
  // target_wrench.wrench.torque.y = 0.0;
  // target_wrench.wrench.torque.z = 0.0;

  // ctrl_wrench_pub.publish(target_wrench);

  // stop controller
  switch_ctrl.request.start_controllers = {};
  switch_ctrl.request.stop_controllers = { cartesian_ctrl_name };
  switch_ctrl.request.timeout = 1.0;
  switch_ctrl.request.strictness = switch_ctrl.request.STRICT;

  if (!ctrl_manager_client.call(switch_ctrl) || !switch_ctrl.response.ok)
  {
    ROS_ERROR("Failed to stop the %s controller '%s'", CONTROLLER_TYPE_STR,
              switch_ctrl.request.stop_controllers[0].c_str());
    return 0;
  }

  ROS_INFO("Waiting for shutdown");
  ros::waitForShutdown();
}
