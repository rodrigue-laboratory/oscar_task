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

/*
 *
 */
StageCallback stageCallbackInsertCustom(moveit::task_constructor::Stage::pointer&& stage_ptr, int before,
                                        const StageCallback& chain_callback = nullptr);

StageCallback stageCallbackInsertBefore(moveit::task_constructor::Stage::pointer&& stage_ptr,
                                        const StageCallback& chain_callback = nullptr);

StageCallback stageCallbackInsertAfter(moveit::task_constructor::Stage::pointer&& stage_ptr,
                                       const StageCallback& chain_callback = nullptr);

}  // namespace mtc
#endif  // UTILS_H_
