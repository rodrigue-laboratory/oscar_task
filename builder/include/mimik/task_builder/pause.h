#pragma once

#include <moveit/task_constructor/task.h>

namespace mimik {
namespace task_builder {
namespace pause {

void setPause(moveit::task_constructor::ContainerBase& container, const std::string& controller_id);

}  // namespace pause
}  // namespace task_builder
}  // namespace mimik
