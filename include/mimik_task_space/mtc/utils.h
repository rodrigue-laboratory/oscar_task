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

class CallbackGenerator
{
public:
  CallbackGenerator();

  /// add callbacks that will affect the stage parameter in the generated callback
  void insertCallback(const StageCallback& callback);

  /// transform stage into a callback and add to the parent container of the stage that
  /// will be called. Inserted wrt. the stage parameter called by the generated callback.
  void insertStageBefore(moveit::task_constructor::Stage::pointer&& stage);
  void insertStageAfter(moveit::task_constructor::Stage::pointer&& stage);

  // cascade of callbacks, depending of the previous methods used
  StageCallback generateCallback();

private:
  StageCallback callback_ = nullptr;
};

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
