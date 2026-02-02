#pragma once

#include <oscar/task_execution/controller_base.h>

#include <geometry_msgs/InertiaStamped.h>

#include <ros/ros.h>
#include <any>
#include <ur_msgs/SetIORequest.h>
#include <ur_msgs/SetPayload.h>
#include <ur_msgs/SetSpeedSliderFraction.h>

namespace oscar {
namespace task_execution {
namespace ur_robot_controllers {

class SetIO : public ControllerBase
{
public:
  SetIO(ros::NodeHandle& nh, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const ur_msgs::SetIORequest& request);

  // bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
  //          planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_;
};

class SetPayload : public ControllerBase
{
public:
  SetPayload(ros::NodeHandle& nh, const std::string& server_name, const geometry_msgs::InertiaStamped& current_inertia);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const ur_msgs::SetPayloadRequest& request);

private:
  const std::string server_name_;
  geometry_msgs::InertiaStamped current_inertia_;
  std::shared_ptr<ros::ServiceClient> service_client_;
};

class SetSpeedSliderFraction : public ControllerBase
{
public:
  SetSpeedSliderFraction(ros::NodeHandle& nh, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const ur_msgs::SetSpeedSliderFractionRequest& request);

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_;
};

}  // namespace ur_robot_controllers
}  // namespace task_execution
}  // namespace oscar
