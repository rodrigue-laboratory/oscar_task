#pragma once

#include <moveit/task_constructor/task.h>

namespace mimik {
namespace task_builder {
namespace biorad {
namespace thermocycler_t100 {

void openLid(moveit::task_constructor::Task& task, const std::string& collision_object_name,
             const std::vector<moveit_msgs::CollisionObject>& lids, const std::string& controller_id);

void closeLid(moveit::task_constructor::Task& task, moveit::task_constructor::Stage* initial_state_ptr,
              const std::string& collision_object_name, const std::vector<moveit_msgs::CollisionObject>& lids,
              const std::string& controller_id);

}  // namespace thermocycler_t100
}  // namespace biorad
}  // namespace task_builder
}  // namespace mimik
