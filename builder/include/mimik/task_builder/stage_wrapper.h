#pragma once

#include <functional>

#include <moveit/task_constructor/properties.h>
#include <moveit/task_constructor/stage.h>
#include <moveit/task_constructor/container.h>

namespace mimik {
namespace task_builder {

/*
 * Add/Modify stage, e.g. used for steering the execution
 */
using StageCallback = std::function<void(moveit::task_constructor::Stage& stage)>;

/*
 *
 */
class StageWrapper
{
public:
  StageWrapper();

  using pointer = std::unique_ptr<StageWrapper>;

  /// add callbacks that will affect the stage parameter in the generated callback
  void insertCallback(const StageCallback& callback);

  /// wrap called stage with this stage
  void insertWrapper(moveit::task_constructor::WrapperBase::pointer&& wrapper);

  /// transform stage into a callback and add to the parent container of the stage that
  /// will be called. Inserted wrt. the stage parameter called by the generated callback.
  void insertStageBefore(moveit::task_constructor::Stage::pointer&& stage);
  void insertStageAfter(moveit::task_constructor::Stage::pointer&& stage);

  // move stages + callbacks + wrappers into the container
  void wrapStage(moveit::task_constructor::ContainerBase& container, moveit::task_constructor::Stage::pointer&& stage);

private:
  std::vector<StageCallback> stage_callbacks_;
  std::vector<moveit::task_constructor::WrapperBase::pointer> wrapper_stages_;
  std::vector<moveit::task_constructor::StageUniquePtr> before_stages_;
  std::vector<moveit::task_constructor::StageUniquePtr> after_stages_;
};

}  // namespace task_builder
}  // namespace mimik
