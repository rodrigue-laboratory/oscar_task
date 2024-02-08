#ifndef MTC_THERMAL_CYCLER_T100_H_
#define MTC_THERMAL_CYCLER_T100_H_

#include <moveit/task_constructor/task.h>

namespace mtc {
namespace biorad {
namespace thermal_cycler_t100 {

void openLid(moveit::task_constructor::Task& task, const std::string& collision_object_name,
             const std::vector<moveit_msgs::CollisionObject>& lids, const std::string& controller_name);

void closeLid(moveit::task_constructor::Task& task, moveit::task_constructor::Stage* initial_state_ptr,
              const std::string& collision_object_name, const std::vector<moveit_msgs::CollisionObject>& lids,
              const std::string& controller_name);

}  // namespace thermal_cycler_t100
}  // namespace biorad
}  // namespace mtc

#endif  // MTC_THERMAL_CYCLER_T100_H_
