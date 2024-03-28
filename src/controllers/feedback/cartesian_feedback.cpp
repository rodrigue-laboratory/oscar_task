#include <mimik_task_space/controllers/feedback/cartesian_feedback.h>

#include <mimik_task_space/mtc/property_helper.h>

#include <task_space_feedback/StartFeedback.h>
#include <std_srvs/Trigger.h>
#include <task_space_feedback/GetPoseFeedback.h>
#include <task_space_feedback/GetTwistFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

#include <task_space_feedback/RelativePoseGoal.h>

#include <mimik_task_space/mtc/cartesian_feedback.h>

namespace controllers {

namespace {

bool isTargetReached(double min_current, double max_current, double target)
{
  // TODO add examples as tests

  if (std::abs(target) == 0.0)
    return true;

  double diff_min = target - min_current;
  double diff_max = target - max_current;

  double abs_diff_min = std::abs(diff_min);
  double abs_diff_max = std::abs(diff_max);

  if (diff_min == diff_max)
  {
    // e.g.  0,  0,  2 =  2,  2 = 2, 2
    // e.g.  0,  0, -2 = -2, -2 = 2, 2
    if (min_current == target)
      return true;

    // cannot infer direction
    return false;
  }
  else if (abs_diff_min == abs_diff_max)
  {
    // e.g.  -2,  2, 0 =  2, -2 = 2, 2

    // cannot infer direction
    return false;
  }
  else if (abs_diff_min < abs_diff_max)
  {
    // e.g. -1,  6, -2 = -1, -8 = 1, 8
    // e.g.  2,  4,  1 = -1, -3 = 1, 3
    // e.g.  2,  3, -1 = -3, -4 = 3, 4
    // e.g. -7, -2, -6 =  1, -4 = 1, 4
    // e.g. -5, -2, -6 = -1,  4 = 1, 4

    if (target > min_current)
      return true;
  }
  else
  {
    // e.g.  2,  4,  6 =  4,  2 = 4, 2
    // e.g. -3, -2,  0 =  3,  2 = 3, 2
    // e.g.  2,  7,  6 =  4, -1 = 4, 1

    if (max_current > target)
      return true;
  }

  return false;
}

void printTargetWrenchStatus(double min_current, double max_current, double target, const std::string& wrench_type,
                             const std::string wrench_unit)
{
  if (std::abs(target) == 0.0)
    return;

  double current;
  if (-target >= 0)
    current = -max_current;
  else
    current = -min_current;

  ROS_ERROR("Failed to apply %f %s to target, max %s applied was %f %s", target, wrench_unit.c_str(),
            wrench_type.c_str(), current, wrench_unit.c_str());
}

void printTargetWrenchTorqueStatus(double min_current, double max_current, double target)
{
  printTargetWrenchStatus(min_current, max_current, target, "torque", "N/m");
}

void printTargetWrenchForceStatus(double min_current, double max_current, double target)
{
  printTargetWrenchStatus(min_current, max_current, target, "force", "N");
}

}  // namespace

CartesianFeedbackStart::CartesianFeedbackStart(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_start_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<task_space_feedback::StartFeedback>(server_name_));
}

ExecuteTaskCallback CartesianFeedbackStart::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  std::string pose_topic_name;
  std::string twist_topic_name;
  std::string wrench_topic_name;

  bool success = true;
  success &= mtc::getPropertyValue(*solution.stage_ptr,
                                   mtc::property_name::cartesian_feedback::CARTESIAN_START_POSE_TOPIC, pose_topic_name);
  success &= mtc::getPropertyValue(
      *solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_START_TWIST_TOPIC, twist_topic_name);
  success &= mtc::getPropertyValue(
      *solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_START_WRENCH_TOPIC, wrench_topic_name);

  /**
   * Create Callback
   */
  return [&service_client_start_feedback = service_client_start_feedback_, pose_topic_name = pose_topic_name,
          twist_topic_name = twist_topic_name, wrench_topic_name = wrench_topic_name

  ](ControllerManager& controller_manager) {
    // 1- Start feedback aggregator
    task_space_feedback::StartFeedback start_feedback_msg;

    if (!pose_topic_name.empty())
      start_feedback_msg.request.pose_topic = pose_topic_name;
    if (!twist_topic_name.empty())
      start_feedback_msg.request.twist_topic = twist_topic_name;
    if (!wrench_topic_name.empty())
      start_feedback_msg.request.wrench_topic = wrench_topic_name;

    if (!service_client_start_feedback->call(start_feedback_msg) || !start_feedback_msg.response.success)
    {
      ROS_ERROR("Failed to start the feedback server '%s'", start_feedback_msg.response.message.c_str());
      return false;
    }
    return true;
  };
}

CartesianFeedbackStop::CartesianFeedbackStop(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_stop_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(server_name_));
}

ExecuteTaskCallback CartesianFeedbackStop::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  /**
   * Create Callback
   */
  return [&service_client_stop_feedback = service_client_stop_feedback_](ControllerManager& controller_manager) {
    std_srvs::Trigger stop_feedback_trigger_msg;
    if (!service_client_stop_feedback->call(stop_feedback_trigger_msg) || !stop_feedback_trigger_msg.response.success)
    {
      ROS_ERROR("Failed to stop the feedback server '%s'", stop_feedback_trigger_msg.response.message.c_str());
      return false;
    }

    return true;
  };
}

CartesianFeedbackGoal::CartesianFeedbackGoal(ros::NodeHandle& nh, const std::string& pose_server_name,
                                             const std::string& twist_server_name,
                                             const std::string& wrench_server_name)
  : pose_server_name_(pose_server_name)
  , twist_server_name_(twist_server_name)
  , wrench_server_name_(wrench_server_name)
  , ControllerBase()
{
  service_client_pose_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<task_space_feedback::GetPoseFeedback>(pose_server_name));

  service_client_twist_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<task_space_feedback::GetTwistFeedback>(twist_server_name));

  service_client_wrench_feedback_ = std::make_shared<ros::ServiceClient>(
      nh.serviceClient<task_space_feedback::GetWrenchFeedback>(wrench_server_name));
}

ExecuteTaskCallback CartesianFeedbackGoal::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */
  task_space_feedback::RelativePoseGoal relative_pose;
  task_space_feedback::TwistGoal twist;
  task_space_feedback::WrenchGoal wrench;
  double timeout;

  bool success = true;
  success &= mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_GOAL_POSE,
                                   relative_pose);
  success &=
      mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_GOAL_TWIST, twist);
  success &=
      mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_GOAL_WRENCH, wrench);
  success &= mtc::getPropertyValue(*solution.stage_ptr, mtc::property_name::cartesian_feedback::CARTESIAN_GOAL_TIMEOUT,
                                   timeout);
  if (!success)
    return nullptr;

  /**
   * Create Callback
   */
  return [&service_client_pose_feedback = service_client_pose_feedback_,      //
          &service_client_twist_feedback = service_client_twist_feedback_,    //
          &service_client_wrench_feedback = service_client_wrench_feedback_,  //
          relative_pose = relative_pose, twist = twist, wrench = wrench,
          timeout = timeout](ControllerManager& controller_manager) {
    // 1- Wait until goals are reached or timedout
    double elapsed_time = 0;
    double duration = 0.001;
    double current_time = ros::Time::now().toSec();

    bool success = false;
    task_space_feedback::GetPoseFeedback pose_feedback_msg;
    task_space_feedback::GetTwistFeedback twist_feedback_msg;
    task_space_feedback::GetWrenchFeedback wrench_feedback_msg;
    while (elapsed_time < timeout)
    {
      bool rc = true;

      // Pose
      if (!relative_pose.topic_name.empty())
      {
        if (service_client_pose_feedback->call(pose_feedback_msg) && pose_feedback_msg.response.success)
        {
          if (relative_pose.relative_pose.pose.position.x != 0.0)
          {
            double target = pose_feedback_msg.response.pose_feedback.initial.pose.position.x +
                            relative_pose.relative_pose.pose.position.x;
            rc &= isTargetReached(pose_feedback_msg.response.pose_feedback.min.pose.position.x,
                                  pose_feedback_msg.response.pose_feedback.max.pose.position.x, target);
          }

          if (relative_pose.relative_pose.pose.position.y != 0.0)
          {
            double target = pose_feedback_msg.response.pose_feedback.initial.pose.position.y +
                            relative_pose.relative_pose.pose.position.y;
            rc &= isTargetReached(pose_feedback_msg.response.pose_feedback.min.pose.position.y,
                                  pose_feedback_msg.response.pose_feedback.max.pose.position.y, target);
          }

          if (relative_pose.relative_pose.pose.position.z != 0.0)
          {
            double target = pose_feedback_msg.response.pose_feedback.initial.pose.position.z +
                            relative_pose.relative_pose.pose.position.z;
            rc &= isTargetReached(pose_feedback_msg.response.pose_feedback.min.pose.position.z,
                                  pose_feedback_msg.response.pose_feedback.max.pose.position.z, target);
          }
        }
        else
        {
          rc &= false;
          ROS_WARN("Failed to get pose feedback '%s'", pose_feedback_msg.response.message.c_str());
        }
      }
      // Twist
      if (!twist.topic_name.empty())
      {
        if (service_client_twist_feedback->call(twist_feedback_msg) && twist_feedback_msg.response.success)
        {
          if (twist.goal.twist.linear.x != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.linear.x,
                                  twist_feedback_msg.response.twist_feedback.max.twist.linear.x,
                                  twist.goal.twist.linear.x);
          }
          if (twist.goal.twist.linear.y != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.linear.y,
                                  twist_feedback_msg.response.twist_feedback.max.twist.linear.y,
                                  twist.goal.twist.linear.y);
          }
          if (twist.goal.twist.linear.z != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.linear.z,
                                  twist_feedback_msg.response.twist_feedback.max.twist.linear.z,
                                  twist.goal.twist.linear.z);
          }
          if (twist.goal.twist.angular.x != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.angular.x,
                                  twist_feedback_msg.response.twist_feedback.max.twist.angular.x,
                                  twist.goal.twist.angular.x);
          }
          if (twist.goal.twist.angular.y != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.angular.y,
                                  twist_feedback_msg.response.twist_feedback.max.twist.angular.y,
                                  twist.goal.twist.angular.y);
          }
          if (twist.goal.twist.angular.z != 0.0)
          {
            rc &= isTargetReached(twist_feedback_msg.response.twist_feedback.min.twist.angular.z,
                                  twist_feedback_msg.response.twist_feedback.max.twist.angular.z,
                                  twist.goal.twist.angular.z);
          }
        }
        else
        {
          rc &= false;
          ROS_WARN("Failed to get twist feedback '%s'", twist_feedback_msg.response.message.c_str());
        }
      }

      // Wrench
      if (!wrench.topic_name.empty())
      {
        if (service_client_wrench_feedback->call(wrench_feedback_msg) && wrench_feedback_msg.response.success)
        {
          if (wrench.goal.wrench.force.x != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.x,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.force.x,
                                  -wrench.goal.wrench.force.x);  // feedback from sensor is opposite from target
          }
          if (wrench.goal.wrench.force.y != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.y,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.force.y,
                                  -wrench.goal.wrench.force.y);
          }
          if (wrench.goal.wrench.force.z != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.z,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.force.z,
                                  -wrench.goal.wrench.force.z);
          }
          if (wrench.goal.wrench.torque.x != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.x,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.x,
                                  -wrench.goal.wrench.torque.x);
          }
          if (wrench.goal.wrench.torque.y != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.y,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.y,
                                  -wrench.goal.wrench.torque.y);
          }
          if (wrench.goal.wrench.torque.z != 0.0)
          {
            rc &= isTargetReached(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.z,
                                  wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.z,
                                  -wrench.goal.wrench.torque.z);
          }
        }
        else
        {
          rc &= false;
          ROS_WARN("Failed to get wrench feedback '%s'", wrench_feedback_msg.response.message.c_str());
        }
      }

      if (rc)
      {
        success = true;
        break;
      }

      ros::Duration(duration).sleep();

      elapsed_time = ros::Time::now().toSec() - current_time;
    }

    if (!success)
    {
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.x,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.x,
                                   wrench.goal.wrench.force.x);
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.y,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.y,
                                   wrench.goal.wrench.force.y);
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.z,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.z,
                                   wrench.goal.wrench.force.z);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.x,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.x,
                                    wrench.goal.wrench.torque.x);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.y,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.y,
                                    wrench.goal.wrench.torque.y);
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.z,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.z,
                                    wrench.goal.wrench.torque.z);

      return false;
    }

    return true;
  };
}  // namespace controllers

}  // namespace controllers
