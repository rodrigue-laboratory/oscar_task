#pragma once

#include <mimik/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/stage.h>

namespace mimik {
namespace task_builder {
namespace move_to_solution {

constexpr char GROUP_NAME[] = "controller_group_name";
constexpr char MAX_DISTANCE[] = "controller_max_distance";
constexpr char TASK_CONTAINER[] = "controller_task_container";

/// Add to callback
void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance,
                         std::shared_ptr<moveit::task_constructor::Stage> pre_stage_ptr = nullptr);

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance,
                                  std::shared_ptr<moveit::task_constructor::Stage> pre_stage_ptr = nullptr);

}  // namespace move_to_solution
}  // namespace task_builder
}  // namespace mimik
