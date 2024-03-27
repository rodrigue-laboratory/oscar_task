#pragma once

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>

#include <ros/ros.h>

namespace controllers {

constexpr std::size_t CARTESIAN_SPACE_DIMENSIONS = 6;

class CartesianFeedbackStart : public ControllerBase
{
public:
  CartesianFeedbackStart(ros::NodeHandle& nh, const std::string& server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_start_feedback_;
};

class CartesianFeedbackStop : public ControllerBase
{
public:
  CartesianFeedbackStop(ros::NodeHandle& nh, const std::string& server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_stop_feedback_;
};

class CartesianFeedbackGoal : public ControllerBase
{
public:
  CartesianFeedbackGoal(ros::NodeHandle& nh, const std::string& pose_server_name, const std::string& twist_server_name,
                        const std::string& wrench_server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string pose_server_name_;
  const std::string twist_server_name_;
  const std::string wrench_server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_pose_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_twist_feedback_;
  std::shared_ptr<ros::ServiceClient> service_client_wrench_feedback_;
};

}  // namespace controllers
