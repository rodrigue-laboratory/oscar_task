#ifndef UTILS_H_
#define UTILS_H_

#include <functional>

#include <moveit/task_constructor/properties.h>
#include <moveit/task_constructor/stage.h>

namespace mtc {

using NamePairs = std::vector<std::pair<std::string, std::string>>;

namespace Stage {

using pointer = moveit::task_constructor::Stage::pointer;

}

/*
 * Add/Modify stage, e.g. used for steering the execution
 */
using StageCallback = std::function<void(moveit::task_constructor::Stage&)>;

}  // namespace mtc
#endif  // UTILS_H_
