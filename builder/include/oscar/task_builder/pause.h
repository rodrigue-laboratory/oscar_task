#pragma once

#include <moveit/task_constructor/task.h>

namespace oscar {
namespace task_builder {
namespace pause {

void setPause(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

void setPause(moveit::task_constructor::ContainerBase& container, const std::string& controller_id);

moveit::task_constructor::Stage::pointer setPause(const std::string& stage_name, const std::string& controller_id);

}  // namespace pause
}  // namespace task_builder
}  // namespace oscar
