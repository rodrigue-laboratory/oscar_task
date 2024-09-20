#include <mimik/task_builder/system/apply_wrench.h>

#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>
#include <mimik/task_builder/robot/cartesian_feedback.h>
#include <mimik/task_builder/tool/robotiq_sensor_ft300.h>

namespace mimik {
namespace task_builder {

ApplyWrenchParameters::ApplyWrenchParameters(

    const std::string& id_fts, const std::string& id_start_feedback, const std::string& id_start_controller,
    const std::string& id_send_wrench_controller, const std::string& id_send_goal_feedback,
    const std::string& controller_name, const std::string& controller_robot_offset_base,
    const std::string& controller_robot_base_link, const std::string& controller_robot_eef_link,
    const std::string& controller_robot_eef_offset, const Eigen::Isometry3d controller_robot_offset_base_extra,
    const Eigen::Isometry3d controller_robot_eef_offset_extra)

  : ID_FTS(id_fts)
  , ID_START_CARTESIAN_FEEDBACK(id_start_feedback)
  , ID_START_CARTESIAN_CONTROLLER(id_start_controller)
  , ID_SEND_WRENCH_CARTESIAN_CONTROLLER(id_send_wrench_controller)
  , ID_SEND_GOAL_CARTESIAN_FEEDBACK(id_send_goal_feedback)
  , CONTROLLER_NAME(controller_name)
  , CONTROLLER_ROBOT_OFFSET_BASE(controller_robot_offset_base)
  , CONTROLLER_ROBOT_BASE_LINK(controller_robot_base_link)
  , CONTROLLER_ROBOT_EEF_LINK(controller_robot_eef_link)
  , CONTROLLER_ROBOT_EEF_OFFSET(controller_robot_eef_offset)
  , CONTROLLER_ROBOT_OFFSET_BASE_EXTRA(controller_robot_offset_base_extra)
  , CONTROLLER_ROBOT_EEF_OFFSET_EXTRA(controller_robot_eef_offset_extra)

{
  controller_spatial_pd_gains.trans_x.p = 0.05;
  controller_spatial_pd_gains.trans_y.p = 0.01;
  controller_spatial_pd_gains.trans_z.p = 0.01;
  controller_spatial_pd_gains.rot_x.p = 0.01;
  controller_spatial_pd_gains.rot_y.p = 0.01;
  controller_spatial_pd_gains.rot_z.p = 0.01;

  controller_config.error_scale = 0.4;
  controller_config.iterations = 5;
  controller_config.publish_state_feedback = true;

  controller_target_wrench = geometry_msgs::WrenchStamped();

  controller_feedback_topics = fzi_cartesian_controllers::fillStateFeedbackTopics(CONTROLLER_NAME);

  feedback_relative_pose_goal = task_space_feedback::RelativePoseGoal();
  feedback_twist_goal = task_space_feedback::TwistGoal();
  feedback_wrench_goal = task_space_feedback::WrenchGoal();
  feedback_timeout = 20;
}

ApplyWrenchParameters::ApplyWrenchParameters(
    const std::string& id_fts, const std::string& id_start_feedback, const std::string& id_start_controller,
    const std::string& id_send_wrench_controller, const std::string& id_send_goal_feedback,
    const std::string& controller_name, const std::string& controller_robot_offset_base,
    const std::string& controller_robot_base_link, const std::string& controller_robot_eef_link,
    const std::string& controller_robot_eef_offset, const Eigen::Isometry3d controller_robot_offset_base_extra,
    const Eigen::Isometry3d controller_robot_eef_offset_extra,

    const fzi_cartesian_controllers::StateFeedbackTopics& controller_feedback_topics,
    const mimik_task_msgs::CartesianPDGains& controller_spatial_pd_gains,
    const cartesian_controller_base::CartesianControllerConfig& controller_config,
    const geometry_msgs::WrenchStamped& controller_target_wrench,
    const task_space_feedback::RelativePoseGoal& feedback_relative_pose_goal,
    const task_space_feedback::TwistGoal& feedback_twist_goal,
    const task_space_feedback::WrenchGoal& feedback_wrench_goal, double feedback_timeout)
  : ID_FTS(id_fts)
  , ID_START_CARTESIAN_FEEDBACK(id_start_feedback)
  , ID_START_CARTESIAN_CONTROLLER(id_start_controller)
  , ID_SEND_WRENCH_CARTESIAN_CONTROLLER(id_send_wrench_controller)
  , ID_SEND_GOAL_CARTESIAN_FEEDBACK(id_send_goal_feedback)
  , CONTROLLER_NAME(controller_name)
  , CONTROLLER_ROBOT_OFFSET_BASE(controller_robot_offset_base)
  , CONTROLLER_ROBOT_BASE_LINK(controller_robot_base_link)
  , CONTROLLER_ROBOT_EEF_LINK(controller_robot_eef_link)
  , CONTROLLER_ROBOT_EEF_OFFSET(controller_robot_eef_offset)
  , CONTROLLER_ROBOT_OFFSET_BASE_EXTRA(controller_robot_offset_base_extra)
  , CONTROLLER_ROBOT_EEF_OFFSET_EXTRA(controller_robot_eef_offset_extra)
  , controller_feedback_topics(controller_feedback_topics)

  // Cartesian Feedback
  , feedback_relative_pose_goal(feedback_relative_pose_goal)
  , feedback_twist_goal(feedback_twist_goal)
  , feedback_wrench_goal(feedback_wrench_goal)
  , feedback_timeout(feedback_timeout)
{
}

void applyWrench(StageWrapper* wrapper, const ApplyWrenchParameters& parameters)
{
  /// Tare FTS
  if (!parameters.ID_FTS.empty())
  {
    auto stage = robotiq::sensor_ft300::tareSensor("tare ft sensor", parameters.ID_FTS);

    wrapper->insertStageBefore(std::move(stage));
  }

  /// Start Cartesian Feedback
  if (!parameters.ID_START_CARTESIAN_FEEDBACK.empty())
  {
    auto stage = cartesian_feedback::startFeedback("start cartesian feedback", parameters.ID_START_CARTESIAN_FEEDBACK,
                                                   parameters.controller_feedback_topics.pose,
                                                   parameters.controller_feedback_topics.twist,
                                                   parameters.controller_feedback_topics.sensor_wrench);

    wrapper->insertStageBefore(std::move(stage));
  }

  /// Compliance controller
  if (!parameters.ID_START_CARTESIAN_CONTROLLER.empty())
  {
    auto stage = fzi_cartesian_controllers::startForceController("start force controller",
                                                                 parameters.ID_START_CARTESIAN_CONTROLLER,  //
                                                                 parameters.controller_spatial_pd_gains,    //
                                                                 parameters.controller_config,              //
                                                                 parameters.CONTROLLER_ROBOT_OFFSET_BASE,   //
                                                                 parameters.CONTROLLER_ROBOT_BASE_LINK,     //
                                                                 parameters.CONTROLLER_ROBOT_EEF_LINK,      //
                                                                 parameters.CONTROLLER_ROBOT_EEF_OFFSET,
                                                                 parameters.CONTROLLER_ROBOT_OFFSET_BASE_EXTRA,
                                                                 parameters.CONTROLLER_ROBOT_EEF_OFFSET_EXTRA);

    wrapper->insertStageBefore(std::move(stage));
  }

  /// Send target wrench
  if (!parameters.ID_SEND_WRENCH_CARTESIAN_CONTROLLER.empty())
  {
    auto stage = fzi_cartesian_controllers::sendWrench(
        "send target wrench", parameters.ID_SEND_WRENCH_CARTESIAN_CONTROLLER, parameters.controller_target_wrench);

    wrapper->insertStageBefore(std::move(stage));
  }

  /// Cartesian Feedback Goal
  if (!parameters.ID_SEND_GOAL_CARTESIAN_FEEDBACK.empty())
  {
    if (parameters.ID_START_CARTESIAN_FEEDBACK.empty())
      ROS_WARN("Feedback not started but goal sent...");

    auto stage = cartesian_feedback::sendGoal("cartesian feedback goal", parameters.ID_SEND_GOAL_CARTESIAN_FEEDBACK,
                                              parameters.feedback_relative_pose_goal, parameters.feedback_twist_goal,
                                              parameters.feedback_wrench_goal, parameters.feedback_timeout);

    wrapper->insertStageBefore(std::move(stage));
  }
}

void stopWrench(StageWrapper* wrapper, const std::string& id_stop_controller,
                const std::string& id_send_wrench_controller, const std::string& id_stop_feedback)
{
  /// Stop cartesian force controller
  if (!id_stop_controller.empty())
  {
    auto stage = fzi_cartesian_controllers::stopForceController("stop cartesian force controller", id_stop_controller);
    wrapper->insertStageBefore(std::move(stage));
  }

  /// Reset target wrench
  if (!id_send_wrench_controller.empty())
  {
    auto stage = fzi_cartesian_controllers::sendWrench("reset target wrench", id_send_wrench_controller,
                                                       geometry_msgs::WrenchStamped());

    wrapper->insertStageBefore(std::move(stage));
  }

  /// Stop cartesian feedback
  if (!id_stop_feedback.empty())
  {
    auto stage = cartesian_feedback::stopFeedback("stop cartesian feedback", id_stop_feedback);

    wrapper->insertStageBefore(std::move(stage));
  }
}

}  // namespace task_builder
}  // namespace mimik
