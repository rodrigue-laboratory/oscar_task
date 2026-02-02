#pragma once

#include <moveit/task_constructor/stage.h>

namespace oscar {
namespace task_builder {

template <typename T>
bool getPropertyValue(const moveit::task_constructor::Stage& stage, const std::string name, T& value);

}
}  // namespace oscar

#include <oscar/task_builder/property_helper_impl.h>
