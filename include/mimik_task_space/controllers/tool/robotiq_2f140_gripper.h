#ifndef ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_
#define ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_

// Mimik Task Space
#include <mimik_task_space/controllers/execute_task.h>

namespace controllers {

ExecuteTaskCallback robotiq2f140Gripper(const std::string& task_id, const moveit::task_constructor::Stage* stage_ptr,
                                        const std::string& controller_name, moveit_msgs::PlanningScene& scene_msg,
                                        const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory_msg);

}  // namespace controllers

#endif  // ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_
