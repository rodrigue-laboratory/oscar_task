#include <oscar/task_builder/robot/move_to_solution.h>

#include <oscar/task_builder/property_names.h>

namespace oscar {
namespace task_builder {
namespace move_to_solution {

void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance,
                         const oscar_task_msgs::MtcTask& pre_stage_msg)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(GROUP_NAME, group_name);
  pmap.set(MAX_DISTANCE, max_distance);
  pmap.set(PRE_STAGE_MSG, pre_stage_msg);
}

void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance)
{
  moveToEndTrajectory(controller_id, group_name, max_distance, oscar_task_msgs::MtcTask());
}

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance,
                                  const oscar_task_msgs::MtcTask& pre_stage_msg)
{
  return [controller_id, group_name, max_distance, pre_stage_msg](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (Move to Solution End Trajectory");

    moveToEndTrajectory(p, controller_id, group_name, max_distance, pre_stage_msg);
  };
}

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance)
{
  return moveToEndTrajectory(controller_id, group_name, max_distance, oscar_task_msgs::MtcTask());
}

}  // namespace move_to_solution
}  // namespace task_builder
}  // namespace oscar
