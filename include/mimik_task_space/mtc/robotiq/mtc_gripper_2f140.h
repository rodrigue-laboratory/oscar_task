#ifndef MTC_GRIPPER_2F140_H_
#define MTC_GRIPPER_2F140_H_

#include <moveit/task_constructor/task.h>

namespace mtc {
namespace robotiq {
namespace gripper_2f140 {

void moveTo(moveit::task_constructor::Task& task, const std::string& stage_name,
            const moveit_msgs::RobotState& robot_state, const std::string& controller_name);

void moveToGap(moveit::task_constructor::Task& task, double gap, const std::string& controller_name);

void closeGripper(moveit::task_constructor::Task& task, const std::string& controller_name);
void openGripper(moveit::task_constructor::Task& task, const std::string& controller_name);

}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace mtc
#endif  // MTC_GRIPPER_2F140_H_
