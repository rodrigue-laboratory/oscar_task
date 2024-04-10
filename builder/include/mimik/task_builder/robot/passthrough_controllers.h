#pragma once

#include <mimik/task_builder/stage_wrapper.h>

namespace mimik {
namespace task_builder {
namespace passthrough_controllers {

void executeTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

StageCallback executeTrajectory(const std::string& controller_id);

}  // namespace passthrough_controllers
}  // namespace task_builder
}  // namespace mimik
