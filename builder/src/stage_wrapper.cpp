#include <mimik/task_builder/stage_wrapper.h>

#include <ros/ros.h>

#include <moveit/task_constructor/container.h>

namespace mimik {
namespace task_builder {

StageWrapper::StageWrapper(){};

void StageWrapper::insertCallback(const StageCallback& callback)
{
  stage_callbacks_.push_back(callback);
}

void StageWrapper::insertWrapper(moveit::task_constructor::WrapperBase::pointer&& wrapper)
{
  wrapper_stages_.push_back(std::move(wrapper));
}

void StageWrapper::insertStageBefore(moveit::task_constructor::Stage::pointer&& stage)
{
  before_stages_.push_back(std::move(stage));
}

void StageWrapper::insertStageAfter(moveit::task_constructor::Stage::pointer&& stage)
{
  after_stages_.push_back(std::move(stage));
}

void StageWrapper::wrapStage(moveit::task_constructor::ContainerBase& container,
                             moveit::task_constructor::Stage::pointer&& stage)
{
  for (std::size_t i = 0; i < before_stages_.size(); ++i)
    container.add(std::move(before_stages_[i]));

  auto raw_stage = stage.get();

  // stage must be
  for (std::size_t i = 0; i < stage_callbacks_.size(); ++i)
    stage_callbacks_[i](*raw_stage);

  if (wrapper_stages_.empty())
  {
    container.add(std::move(stage));
  }
  else
  {
    auto child = std::move(stage);

    for (std::size_t i = 0; i < wrapper_stages_.size(); ++i)
    {
      wrapper_stages_[i]->insert(std::move(child));

      // update child stage
      child = std::move(wrapper_stages_[i]);
    }

    container.add(std::move(child));
  }

  for (std::size_t i = 0; i < after_stages_.size(); ++i)
    container.add(std::move(after_stages_[i]));

  // cleanup
  before_stages_.clear();
  stage_callbacks_.clear();
  after_stages_.clear();
  wrapper_stages_.clear();
}

}  // namespace task_builder
}  // namespace mimik
