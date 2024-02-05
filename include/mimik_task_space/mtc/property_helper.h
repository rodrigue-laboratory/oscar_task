#ifndef PROPERTY_HELPER_H_
#define PROPERTY_HELPER_H_

#include <moveit/task_constructor/stage.h>

namespace mtc {

template <typename T>
bool getPropertyValue(const moveit::task_constructor::Stage& stage, const std::string name, T& value);

}

#include <mimik_task_space/mtc/property_helper_impl.h>

#endif  // PROPERTY_HELPER_H_
