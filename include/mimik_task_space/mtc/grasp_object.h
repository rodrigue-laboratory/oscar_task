#ifndef GRASP_OBJECT_H_
#define GRASP_OBJECT_H_

#include <moveit/task_constructor/task.h>

namespace mtc {

void graspObject(moveit::task_constructor::Task& task, const std::string& stage_name, const std::string& object_name,
                 const std::string& object_grasp_link, const Eigen::Isometry3d& object_grasp_offset,
                 double pre_gap_size, double gap_size, moveit::task_constructor::Stage* initial_state_ptr,
                 double angle_delta,  //
                 std::vector<std::pair<std::string, std::string>>& allow_collision_names,
                 std::set<std::string>& attached_object_names, const std::string& controller_name);

}  // namespace mtc

#endif  // GRASP_OBJECT_H_
