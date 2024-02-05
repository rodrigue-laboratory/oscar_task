#ifndef MTC_GRIPPER_2F140_H_
#define MTC_GRIPPER_2F140_H_

#include <moveit/task_constructor/task.h>

namespace mtc {
namespace robotiq {
namespace gripper_2f140 {

void moveToJoint(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                 const std::string& stage_name, const moveit_msgs::RobotState& robot_state,
                 const std::string& controller_name, double gap_size, double gap_size_offset, double speed,
                 double effort_scaling);

void moveToGap(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
               const std::string& stage_name, const std::string& controller_name, double gap_size,
               double gap_size_offset, double speed, double effort_scaling);

void closeGripper(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                  const std::string& controller_name, double speed, double effort_scaling);
void openGripper(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                 const std::string& controller_name, double speed, double effort_scaling);

}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace mtc
#endif  // MTC_GRIPPER_2F140_H_
