#pragma once

#include <moveit/task_constructor/task.h>

namespace mimik {
namespace task_builder {
namespace timeout {

constexpr char TIMEOUT[] = "timeout";

void setTimeout(moveit::task_constructor::ContainerBase& container, const std::string& controller_id, double timeout);

}  // namespace timeout
}  // namespace task_builder
}  // namespace mimik
