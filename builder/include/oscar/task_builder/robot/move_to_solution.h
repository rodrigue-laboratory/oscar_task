#pragma once

#include <oscar/task_builder/stage_wrapper.h>
#include <oscar_task_msgs/MtcTask.h>

#include <moveit/task_constructor/stage.h>

namespace oscar {
namespace task_builder {
namespace move_to_solution {

constexpr char GROUP_NAME[] = "controller_group_name";
constexpr char MAX_DISTANCE[] = "controller_max_distance";
constexpr char PRE_STAGE_MSG[] = "controller_pre_stage_msg";

/// Add to callback
void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance);

void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance,
                         const oscar_task_msgs::MtcTask& pre_stage_msg);

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance);

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance,
                                  const oscar_task_msgs::MtcTask& pre_stage_msg);

}  // namespace move_to_solution
}  // namespace task_builder
}  // namespace oscar
