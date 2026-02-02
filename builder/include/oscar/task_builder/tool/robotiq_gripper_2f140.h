#pragma once

#include <moveit/task_constructor/task.h>

namespace oscar {
namespace task_builder {
namespace robotiq {
namespace gripper_2f140 {

constexpr double MIN_SPEED = 0.030;  // [m/s]
constexpr double MAX_SPEED = 0.250;  // [m/s]

constexpr double MIN_GAP_SIZE = 0.0;    // [m]
constexpr double MAX_GAP_SIZE = 0.140;  // [m]

void moveToGap(moveit::task_constructor::ContainerBase& task, const std::string& stage_name,
               const std::string& controller_name, double gap_size, double gap_size_offset, double speed,
               double effort_scaling);

moveit::task_constructor::Stage::pointer closeGripper(const std::string& controller_name, double speed,
                                                      double effort_scaling);

void closeGripper(moveit::task_constructor::ContainerBase& task, const std::string& controller_name, double speed,
                  double effort_scaling);

moveit::task_constructor::Stage::pointer openGripper(const std::string& controller_name, double speed,
                                                     double effort_scaling);

void openGripper(moveit::task_constructor::ContainerBase& task, const std::string& controller_name, double speed,
                 double effort_scaling);

moveit::task_constructor::Stage::pointer moveToJoint(const std::string& stage_name,
                                                     const moveit_msgs::RobotState& robot_state,
                                                     const std::string& controller_name, double speed,
                                                     double effort_scaling);

void moveToJoint(moveit::task_constructor::ContainerBase& task, const std::string& stage_name,
                 const moveit_msgs::RobotState& robot_state, const std::string& controller_name, double speed,
                 double effort_scaling);

moveit::task_constructor::Stage::pointer moveToGap(const std::string& stage_name, const std::string& controller_name,
                                                   double gap_size, double gap_size_offset, double speed,
                                                   double effort_scaling);
}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace task_builder
}  // namespace oscar
