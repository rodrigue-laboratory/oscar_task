#include <oscar/task_execution/robot/cartesian_feedback.h>

#include <oscar/task_builder/property_helper.h>
#include <oscar/task_builder/robot/cartesian_feedback.h>

#include <task_space_feedback/StartFeedback.h>
#include <std_srvs/Trigger.h>
#include <task_space_feedback/GetPoseFeedback.h>
#include <task_space_feedback/GetTwistFeedback.h>
#include <task_space_feedback/GetWrenchFeedback.h>

// #include <cstdlib>
// #include <string>
namespace oscar {
namespace task_execution {
namespace cartesian_feedback {

namespace {
struct WrenchTargetReached
{
  std::size_t ctr_force_x = 0;
  std::size_t ctr_force_y = 0;
  std::size_t ctr_force_z = 0;

  std::size_t ctr_torque_x = 0;
  std::size_t ctr_torque_y = 0;
  std::size_t ctr_torque_z = 0;
};

double addAbsoluteToleranceToTarget(double tolerance, double target)
{
  if (target >= 0)
  {
    return target + (-tolerance / 2.0);
  }

  return target + (tolerance / 2.0);
}

bool isTargetReached(double initial, double current, double target)
{
  if (initial > target)
  {
    if (current < target)
      return true;
    return false;
  }
  else
  {
    if (current > target)
      return true;
    return false;
  }
}

bool isTargetReached2(double min_current, double max_current, double target)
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

StartFeedback::StartFeedback(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_start_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<task_space_feedback::StartFeedback>(server_name_));
}

bool StartFeedback::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                      planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  Parameters params;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::cartesian_feedback::CARTESIAN_START_POSE_TOPIC, params.pose_topic_name);
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::cartesian_feedback::CARTESIAN_START_TWIST_TOPIC, params.twist_topic_name);
  success &= task_builder::getPropertyValueReverse(
      properties, task_builder::cartesian_feedback::CARTESIAN_START_WRENCH_TOPIC, params.wrench_topic_name);

  if (!success)
    return false;

  any_params = std::move(params);

  return true;
};

bool StartFeedback::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  const auto& params = std::any_cast<const Parameters&>(any_params);
  return run(params.pose_topic_name, params.twist_topic_name, params.wrench_topic_name);
}

bool StartFeedback::run(const std::string& pose_topic, const std::string& twist_topic, const std::string& wrench_topic)
{
  task_space_feedback::StartFeedback start_feedback_msg;

  if (!pose_topic.empty())
    start_feedback_msg.request.pose_topic = pose_topic;
  if (!twist_topic.empty())
    start_feedback_msg.request.twist_topic = twist_topic;
  if (!wrench_topic.empty())
    start_feedback_msg.request.wrench_topic = wrench_topic;

  if (!service_client_start_feedback_->call(start_feedback_msg))
  {
    ROS_ERROR_STREAM("Failed to call the task_space_feedback::StartFeedback service '" << server_name_ << "'");
    return false;
  }

  if (!start_feedback_msg.response.success)
  {
    ROS_ERROR_STREAM("Unsuccessful response from task_space_feedback::StartFeedback service: "
                     << start_feedback_msg.response.message);
    return false;
  }

  return true;
}

StopFeedback::StopFeedback(ros::NodeHandle& nh, const std::string& server_name)
  : server_name_(server_name), ControllerBase()

{
  service_client_stop_feedback_ =
      std::make_shared<ros::ServiceClient>(nh.serviceClient<std_srvs::Trigger>(server_name_));
}

bool StopFeedback::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                     planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  return true;
}

bool StopFeedback::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  return run();
}

bool StopFeedback::run()
{
  std_srvs::Trigger stop_feedback_trigger_msg;
  if (!service_client_stop_feedback_->call(stop_feedback_trigger_msg))
  {
    ROS_ERROR_STREAM("Failed to call the task_space_feedback::StopFeedback service '" << server_name_ << "'");
    return false;
  }

  if (!stop_feedback_trigger_msg.response.success)
  {
    ROS_ERROR_STREAM("Unsuccessful response from task_space_feedback::StopFeedback service: "
                     << stop_feedback_trigger_msg.response.message);
    return false;
  }

  return true;
}

SendGoal::SendGoal(ros::NodeHandle& nh, const std::string& pose_server_name, const std::string& twist_server_name,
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

bool SendGoal::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                 planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  Parameters params;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::cartesian_feedback::CARTESIAN_GOAL_POSE,
                                                   params.relative_pose);
  success &= task_builder::getPropertyValueReverse(properties, task_builder::cartesian_feedback::CARTESIAN_GOAL_TWIST,
                                                   params.twist);
  success &= task_builder::getPropertyValueReverse(properties, task_builder::cartesian_feedback::CARTESIAN_GOAL_WRENCH,
                                                   params.wrench);
  success &= task_builder::getPropertyValueReverse(properties, task_builder::cartesian_feedback::CARTESIAN_GOAL_TIMEOUT,
                                                   params.timeout);
  if (!success)
    return false;

  any_params = std::move(params);
  return true;
}

bool SendGoal::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  const auto& params = std::any_cast<const Parameters&>(any_params);
  return run(params.relative_pose, params.twist, params.wrench, params.timeout);
}

bool SendGoal::run(const task_space_feedback::RelativePoseGoal& relative_pose,
                   const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
                   double timeout)
{
  double elapsed_time = 0;
  double duration = 0.001;
  double current_time = ros::Time::now().toSec();

  std::size_t consecutive_reaches = 20;

  WrenchTargetReached target_wrench_counter;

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
      if (service_client_pose_feedback_->call(pose_feedback_msg) && pose_feedback_msg.response.success)
      {
        if (relative_pose.check_position_x)
        {
          double target =
              pose_feedback_msg.response.pose_feedback.initial.pose.position.x + relative_pose.goal.pose.position.x;

          rc &= isTargetReached2(pose_feedback_msg.response.pose_feedback.min.pose.position.x,
                                 pose_feedback_msg.response.pose_feedback.max.pose.position.x, target);
        }

        if (relative_pose.check_position_y)
        {
          double target =
              pose_feedback_msg.response.pose_feedback.initial.pose.position.y + relative_pose.goal.pose.position.y;

          rc &= isTargetReached2(pose_feedback_msg.response.pose_feedback.min.pose.position.y,
                                 pose_feedback_msg.response.pose_feedback.max.pose.position.y, target);
        }

        if (relative_pose.check_position_z)
        {
          double target =
              pose_feedback_msg.response.pose_feedback.initial.pose.position.z + relative_pose.goal.pose.position.z;

          rc &= isTargetReached2(pose_feedback_msg.response.pose_feedback.min.pose.position.z,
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
      if (service_client_twist_feedback_->call(twist_feedback_msg) && twist_feedback_msg.response.success)
      {
        if (twist.check_linear_velocity_x)
        {
          double target = twist.goal.twist.linear.x;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.linear.x,
                                 twist_feedback_msg.response.twist_feedback.max.twist.linear.x, target);
        }
        if (twist.check_linear_velocity_y)
        {
          double target = twist.goal.twist.linear.y;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.linear.y,
                                 twist_feedback_msg.response.twist_feedback.max.twist.linear.y, target);
        }
        if (twist.check_linear_velocity_z)
        {
          double target = twist.goal.twist.linear.z;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.linear.z,
                                 twist_feedback_msg.response.twist_feedback.max.twist.linear.z, target);
        }
        if (twist.check_angular_velocity_x)
        {
          double target = twist.goal.twist.angular.x;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.angular.x,
                                 twist_feedback_msg.response.twist_feedback.max.twist.angular.x, target);
        }
        if (twist.check_angular_velocity_y)
        {
          double target = twist.goal.twist.angular.y;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.angular.y,
                                 twist_feedback_msg.response.twist_feedback.max.twist.angular.y, target);
        }
        if (twist.check_angular_velocity_z)
        {
          double target = twist.goal.twist.angular.z;

          rc &= isTargetReached2(twist_feedback_msg.response.twist_feedback.min.twist.angular.z,
                                 twist_feedback_msg.response.twist_feedback.max.twist.angular.z, target);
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
      if (service_client_wrench_feedback_->call(wrench_feedback_msg) && wrench_feedback_msg.response.success)
      {
        if (wrench.check_force_x)
        {
          // feedback from sensor is opposite from target
          double target = -wrench.goal.wrench.force.x;

          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.force.x,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.force.x, target))
            target_wrench_counter.ctr_force_x++;
          else
            target_wrench_counter.ctr_force_x = 0;

          if (target_wrench_counter.ctr_force_x >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
        }
        if (wrench.check_force_y)
        {
          double target = -wrench.goal.wrench.force.y;
          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.force.y,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.force.y, target))
            target_wrench_counter.ctr_force_y++;
          else
            target_wrench_counter.ctr_force_y = 0;

          if (target_wrench_counter.ctr_force_y >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
        }
        if (wrench.check_force_z)
        {
          double target = -wrench.goal.wrench.force.z;
          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.force.z,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.force.z, target))
            target_wrench_counter.ctr_force_z++;
          else
            target_wrench_counter.ctr_force_z = 0;

          if (target_wrench_counter.ctr_force_z >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
        }
        if (wrench.check_torque_x)
        {
          double target = -wrench.goal.wrench.torque.x;
          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.torque.x,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.torque.x, target))
            target_wrench_counter.ctr_torque_x++;
          else
            target_wrench_counter.ctr_torque_x = 0;

          if (target_wrench_counter.ctr_torque_x >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
        }
        if (wrench.check_torque_y)
        {
          double target = -wrench.goal.wrench.torque.y;
          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.torque.y,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.torque.y, target))
            target_wrench_counter.ctr_torque_y++;
          else
            target_wrench_counter.ctr_torque_y = 0;

          if (target_wrench_counter.ctr_torque_y >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
        }
        if (wrench.check_torque_z)
        {
          double target = -wrench.goal.wrench.torque.z;
          if (isTargetReached(wrench_feedback_msg.response.wrench_feedback.initial.wrench.torque.z,
                              wrench_feedback_msg.response.wrench_feedback.current.wrench.torque.z, target))
            target_wrench_counter.ctr_torque_z++;
          else
            target_wrench_counter.ctr_torque_z = 0;

          if (target_wrench_counter.ctr_torque_z >= consecutive_reaches)
            rc &= true;
          else
            rc &= false;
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
    if (wrench.check_force_x)
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.x,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.x,
                                   wrench.goal.wrench.force.x);
    if (wrench.check_force_y)
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.y,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.y,
                                   wrench.goal.wrench.force.y);
    if (wrench.check_force_z)
      printTargetWrenchForceStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.force.z,
                                   wrench_feedback_msg.response.wrench_feedback.max.wrench.force.z,
                                   wrench.goal.wrench.force.z);
    if (wrench.check_torque_x)
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.x,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.x,
                                    wrench.goal.wrench.torque.x);
    if (wrench.check_torque_y)
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.y,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.y,
                                    wrench.goal.wrench.torque.y);
    if (wrench.check_torque_z)
      printTargetWrenchTorqueStatus(wrench_feedback_msg.response.wrench_feedback.min.wrench.torque.z,
                                    wrench_feedback_msg.response.wrench_feedback.max.wrench.torque.z,
                                    wrench.goal.wrench.torque.z);

    ROS_ERROR_STREAM("wrench goal:\n" << wrench);
    ROS_ERROR_STREAM("wrench feedback:\n" << wrench_feedback_msg.response.wrench_feedback);
    ROS_ERROR_STREAM("relative pose goal:\n" << relative_pose);
    ROS_ERROR_STREAM("relative pose feedback:\n" << pose_feedback_msg.response.pose_feedback);
    ROS_ERROR_STREAM("twist goal:\n" << twist);
    ROS_ERROR_STREAM("twist feedback:\n" << twist_feedback_msg.response.twist_feedback);

    return false;
  }

  return true;
}

}  // namespace cartesian_feedback
}  // namespace task_execution
}  // namespace oscar
