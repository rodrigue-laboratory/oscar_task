#pragma once

#include <moveit/task_constructor/stage.h>
#include <geometry_msgs/Wrench.h>

#include <task_space_feedback/RelativePoseGoal.h>
#include <task_space_feedback/TwistGoal.h>
#include <task_space_feedback/WrenchGoal.h>

#include <mimik/task_builder/stage_wrapper.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <mimik_task_msgs/CartesianPDGains.h>
#include <cartesian_controller_base/CartesianControllerConfig.h>

namespace mimik {
namespace task_builder {

struct ApplyWrenchParameters
{
  ApplyWrenchParameters(const std::string& id_fts, const std::string& id_start_feedback,
                        const std::string& id_start_controller, const std::string& id_send_wrench_controller,
                        const std::string& id_send_goal_feedback, const std::string& controller_name,
                        const std::string& controller_robot_offset_base, const std::string& controller_robot_base_link,
                        const std::string& controller_robot_eef_link, const std::string& controller_robot_eef_offset,
                        const Eigen::Isometry3d controller_robot_offset_base_extra,
                        const Eigen::Isometry3d controller_robot_eef_offset_extra);

  ApplyWrenchParameters(const std::string& id_fts, const std::string& id_start_feedback,
                        const std::string& id_start_controller, const std::string& id_send_wrench_controller,
                        const std::string& id_send_goal_feedback, const std::string& controller_name,
                        const std::string& controller_robot_offset_base, const std::string& controller_robot_base_link,
                        const std::string& controller_robot_eef_link, const std::string& controller_robot_eef_offset,
                        const Eigen::Isometry3d controller_robot_offset_base_extra,
                        const Eigen::Isometry3d controller_robot_eef_offset_extra,
                        const fzi_cartesian_controllers::StateFeedbackTopics& controller_feedback_topics,
                        const mimik_task_msgs::CartesianPDGains& controller_spatial_pd_gains,
                        const cartesian_controller_base::CartesianControllerConfig& controller_config,
                        const geometry_msgs::WrenchStamped& controller_target_wrench,
                        const task_space_feedback::RelativePoseGoal& feedback_relative_pose_goal,
                        const task_space_feedback::TwistGoal& feedback_twist_goal,
                        const task_space_feedback::WrenchGoal& feedback_wrench_goal, double feedback_timeout);

  const std::string ID_FTS;
  const std::string ID_START_CARTESIAN_FEEDBACK;
  const std::string ID_START_CARTESIAN_CONTROLLER;
  const std::string ID_SEND_WRENCH_CARTESIAN_CONTROLLER;
  const std::string ID_SEND_GOAL_CARTESIAN_FEEDBACK;

  const std::string CONTROLLER_NAME;

  const std::string CONTROLLER_ROBOT_OFFSET_BASE;              // Robot link or Collision object/subframe
  const std::string CONTROLLER_ROBOT_BASE_LINK;                // Must be a robot link
  const std::string CONTROLLER_ROBOT_EEF_LINK;                 // Must be a robot link
  const std::string CONTROLLER_ROBOT_EEF_OFFSET;               // Robot link or Collision object/subframe
  const Eigen::Isometry3d CONTROLLER_ROBOT_OFFSET_BASE_EXTRA;  // Robot link or Collision object/subframe
  const Eigen::Isometry3d CONTROLLER_ROBOT_EEF_OFFSET_EXTRA;   // Robot link or Collision object/subframe

  // FZI Cartesian Force Controller
  fzi_cartesian_controllers::StateFeedbackTopics controller_feedback_topics;

  mimik_task_msgs::CartesianPDGains controller_spatial_pd_gains;
  cartesian_controller_base::CartesianControllerConfig controller_config;
  geometry_msgs::WrenchStamped controller_target_wrench;

  // Cartesian Feedback
  task_space_feedback::RelativePoseGoal feedback_relative_pose_goal;
  task_space_feedback::TwistGoal feedback_twist_goal;
  task_space_feedback::WrenchGoal feedback_wrench_goal;
  double feedback_timeout;
};

void applyWrench(StageWrapper* wrapper, const ApplyWrenchParameters& parameters);
void stopWrench(StageWrapper* wrapper, const std::string& id_stop_controller,
                const std::string& id_send_wrench_controller, const std::string& id_stop_feedback);

}  // namespace task_builder
}  // namespace mimik
