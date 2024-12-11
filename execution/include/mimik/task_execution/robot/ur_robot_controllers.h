#pragma once

#include <mimik/task_execution/controller_base.h>

#include <geometry_msgs/InertiaStamped.h>

#include <ros/ros.h>

namespace mimik {
namespace task_execution {
namespace ur_robot_controllers {

class SetIO : public ControllerBase
{
public:
  SetIO(ros::NodeHandle& nh, const std::string& server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_;
};

class SetPayload : public ControllerBase
{
public:
  SetPayload(ros::NodeHandle& nh, const std::string& server_name, const geometry_msgs::InertiaStamped& current_inertia);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;
  geometry_msgs::InertiaStamped current_inertia_;
  std::shared_ptr<ros::ServiceClient> service_client_;
};

class SetSpeedSliderFraction : public ControllerBase
{
public:
  SetSpeedSliderFraction(ros::NodeHandle& nh, const std::string& server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_;
};

}  // namespace ur_robot_controllers
}  // namespace task_execution
}  // namespace mimik
