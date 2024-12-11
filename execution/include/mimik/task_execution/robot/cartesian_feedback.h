#pragma once

#include <mimik/task_execution/controller_base.h>

#include <ros/ros.h>

namespace mimik {
namespace task_execution {
namespace cartesian_feedback {

class StartFeedback : public ControllerBase
{
public:
  StartFeedback(ros::NodeHandle& nh, const std::string& server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_start_feedback_;
};

class StopFeedback : public ControllerBase
{
public:
  StopFeedback(ros::NodeHandle& nh, const std::string& server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_stop_feedback_;
};

class SendGoal : public ControllerBase
{
public:
  SendGoal(ros::NodeHandle& nh, const std::string& pose_server_name, const std::string& twist_server_name,
           const std::string& wrench_server_name);

  bool run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
           planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager) override;

private:
  const std::string pose_server_name_;
  const std::string twist_server_name_;
  const std::string wrench_server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_pose_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_twist_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_wrench_feedback_;
};

}  // namespace cartesian_feedback
}  // namespace task_execution
}  // namespace mimik
