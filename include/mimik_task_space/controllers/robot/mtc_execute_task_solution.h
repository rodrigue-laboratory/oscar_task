#ifndef MTC_EXECUTE_TASK_SOLUTION_H_
#define MTC_EXECUTE_TASK_SOLUTION_H_

// Mimik Task Space
#include <mimik_task_space/controllers/execute_task.h>

namespace controllers {

ExecuteTaskCallback mtcExecuteTaskSolution(const std::string& task_id, const moveit::task_constructor::Stage* stage_ptr,
                                           const std::string& controller_name, moveit_msgs::PlanningScene& scene_msg,
                                           const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory_msg);

}

#endif  // MTC_EXECUTE_TASK_SOLUTION_H_
