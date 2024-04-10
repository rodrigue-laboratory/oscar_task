#pragma once

#include <moveit/task_constructor/stage.h>

namespace mimik {
namespace task_builder {

template <typename T>
bool getPropertyValue(const moveit::task_constructor::Stage& stage, const std::string name, T& value);

}
}  // namespace mimik

#include <mimik/task_builder/property_helper_impl.h>
