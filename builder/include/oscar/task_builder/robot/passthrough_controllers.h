#pragma once

#include <oscar/task_builder/stage_wrapper.h>

namespace oscar {
namespace task_builder {
namespace passthrough_controllers {

void executeTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

StageCallback executeTrajectory(const std::string& controller_id);

}  // namespace passthrough_controllers
}  // namespace task_builder
}  // namespace oscar
