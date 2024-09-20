#include <mimik/task_builder/robot/move_to_solution.h>

#include <mimik/task_builder/property_names.h>

namespace mimik {
namespace task_builder {
namespace move_to_solution {

void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance,
                         std::shared_ptr<moveit::task_constructor::Stage> pre_stage_ptr)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(GROUP_NAME, group_name);
  pmap.set(MAX_DISTANCE, max_distance);
  pmap.set(TASK_CONTAINER, pre_stage_ptr);
}

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance,
                                  std::shared_ptr<moveit::task_constructor::Stage> pre_stage_ptr)
{
  return [controller_id, group_name, max_distance, pre_stage_ptr](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (Move to Solution End Trajectory");

    moveToEndTrajectory(p, controller_id, group_name, max_distance, pre_stage_ptr);
  };
}

}  // namespace move_to_solution
}  // namespace task_builder
}  // namespace mimik
