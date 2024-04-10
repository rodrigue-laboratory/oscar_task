#pragma once

#include <mimik/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/stage.h>

namespace mimik {
namespace task_builder {
namespace move_to_solution {

constexpr char GROUP_NAME[] = "controller_group_name";
constexpr char MAX_DISTANCE[] = "controller_max_distance";

/// Add to callback
void moveToEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                         const std::string& group_name, double max_distance);

StageCallback moveToEndTrajectory(const std::string& controller_id, const std::string& group_name, double max_distance);

}  // namespace move_to_solution
}  // namespace task_builder
}  // namespace mimik
