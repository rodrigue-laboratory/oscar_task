#pragma once

#include <mimik/task_execution/controller_base.h>

#include <ros/ros.h>

#include <task_space_feedback/RelativePoseGoal.h>
#include <task_space_feedback/TwistGoal.h>
#include <task_space_feedback/WrenchGoal.h>

namespace mimik {
namespace task_execution {
namespace cartesian_feedback {

class StartFeedback : public ControllerBase
{
public:
  struct Parameters
  {
    std::string pose_topic_name;
    std::string twist_topic_name;
    std::string wrench_topic_name;
  };

  StartFeedback(ros::NodeHandle& nh, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const std::string& pose_topic, const std::string& twist_topic, const std::string& wrench_topic);

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_start_feedback_;
};

class StopFeedback : public ControllerBase
{
public:
  StopFeedback(ros::NodeHandle& nh, const std::string& server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run();

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_stop_feedback_;
};

class SendGoal : public ControllerBase
{
public:
  struct Parameters
  {
    task_space_feedback::RelativePoseGoal relative_pose;
    task_space_feedback::TwistGoal twist;
    task_space_feedback::WrenchGoal wrench;
    double timeout;
  };

  SendGoal(ros::NodeHandle& nh, const std::string& pose_server_name, const std::string& twist_server_name,
           const std::string& wrench_server_name);

  bool loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                         planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params) override;

  bool runMtcSolution(const std::any& any_params, ControllerManager& controller_manager) override;
  bool run(const task_space_feedback::RelativePoseGoal& relative_pose, const task_space_feedback::TwistGoal& twist,
           const task_space_feedback::WrenchGoal& wrench, double timeout);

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
