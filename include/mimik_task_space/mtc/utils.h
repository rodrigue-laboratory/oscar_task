#ifndef UTILS_H_
#define UTILS_H_

#include <functional>

#include <moveit/task_constructor/properties.h>

namespace mtc {

/*
 * Add/Modify stage properties, e.g. used for steering the execution
 */
using StagePropertyCallback = std::function<void(moveit::task_constructor::PropertyMap&)>;

using NamePairs = std::vector<std::pair<std::string, std::string>>;

}  // namespace mtc
#endif  // UTILS_H_
