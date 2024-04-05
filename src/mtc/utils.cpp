#include <mimik_task_space/mtc/utils.h>
#include <ros/ros.h>
#include <moveit/task_constructor/container.h>

namespace mtc {

CallbackGenerator::CallbackGenerator(){};

void CallbackGenerator::insertCallback(const StageCallback& callback)
{
  post_stage_callbacks_.push_back(callback);
}

void CallbackGenerator::wrapStage(moveit::task_constructor::Stage::pointer&& stage)
{
  wrapper_stages_.push_back(std::move(stage));
}

void CallbackGenerator::insertStageBefore(moveit::task_constructor::Stage::pointer&& stage_ptr)
{
  before_stages_.push_back(std::move(stage_ptr));
}

void CallbackGenerator::insertStageAfter(moveit::task_constructor::Stage::pointer&& stage_ptr)
{
  after_stages_.push_back(std::move(stage_ptr));
}

// move stages + callbacks + wrappers into the container
void CallbackGenerator::moveStagesToContainer(moveit::task_constructor::ContainerBase& container,
                                              moveit::task_constructor::Stage::pointer&& stage_ptr)
{
  for (std::size_t i = 0; i < before_stages_.size(); ++i)
    container.add(std::move(before_stages_[i]));

  auto stage = stage_ptr.get();

  // stage must be
  for (std::size_t i = 0; i < post_stage_callbacks_.size(); ++i)
    post_stage_callbacks_[i](*stage);

  if (wrapper_stages_.empty())
  {
    container.add(std::move(stage_ptr));
  }
  else
  {
    // for (std::size_t i = 0; i < wrapper_stages.size(); ++i)
    // {
    //   wrapper_stages[i]
    // }
  }

  for (std::size_t i = 0; i < after_stages_.size(); ++i)
    container.add(std::move(after_stages_[i]));
}

}  // namespace mtc
