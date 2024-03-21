#include <mimik_task_space/mtc/utils.h>
#include <ros/ros.h>
#include <moveit/task_constructor/container.h>

namespace mtc {

namespace {

int getStageIndex(moveit::task_constructor::Stage& stage)
{
  auto parent = stage.parentNonConst();
  if (parent)
  {
    // do backward iteration (should be the first to match)
    for (std::size_t i = parent->numChildren(); i--;)
    {
      if (&stage == (*parent)[i])
        return i;
    }
    ROS_WARN_STREAM("Did not find the stage in it's parent container.");
  }
  else
  {
    ROS_WARN_STREAM("Stage " << stage.name() << " has no parent container. Cannot add stage prior the");
  }

  return -1;
}

void insertBefore(moveit::task_constructor::Stage::pointer&& stage_ptr, moveit::task_constructor::Stage& stage,
                  int before)
{
  int base_index = getStageIndex(stage);
  if (base_index < 0)
    return;

  ROS_INFO_STREAM("base index = " << base_index);

  int index = base_index + before;
  ROS_INFO_STREAM("before " << before);

  if (index < 0)
  {
    ROS_WARN_STREAM("Stage " << stage.name() << " has an index of " << base_index
                             << ". Cannot insert into container before " << before << " stages.");
    return;
  }
  else if (index > stage.parent()->numChildren())
  {
    ROS_WARN_STREAM("Stage " << stage.name() << " has an index of " << base_index
                             << ". Cannot insert past container size " << before << " stages.");

    return;
  }
  else if (index == stage.parent()->numChildren())
  {
    ROS_INFO("Adding stage");
    stage.parentNonConst()->add(std::move(stage_ptr));
  }
  else
  {
    ROS_WARN_STREAM("inserting to index = " << index);
    stage.parentNonConst()->insert(std::move(stage_ptr), index);
  }
}

}  // namespace

StageCallback stageCallbackInsertCustom(moveit::task_constructor::Stage::pointer&& stage_ptr, int before,
                                        const StageCallback& chain_callback)
{
  // Hack for storing a unique_ptr into a std::function
  // https://stackoverflow.com/a/56940702
  auto pp_stage = std::make_shared<std::unique_ptr<moveit::task_constructor::Stage>>(std::move(stage_ptr));

  return [pp_stage, before, &chain_callback](moveit::task_constructor::Stage& stage) {
    if (chain_callback)
      chain_callback(stage);

    if (*pp_stage)
      insertBefore(std::move(*pp_stage), stage, before);
    else
      ROS_ERROR("Stage not found");
  };
}

StageCallback stageCallbackInsertBefore(moveit::task_constructor::Stage::pointer&& stage_ptr,
                                        const StageCallback& chain_callback)
{
  return stageCallbackInsertCustom(std::move(stage_ptr), 0, chain_callback);
}

StageCallback stageCallbackInsertAfter(moveit::task_constructor::Stage::pointer&& stage_ptr,
                                       const StageCallback& chain_callback)
{
  return stageCallbackInsertCustom(std::move(stage_ptr), +1, chain_callback);
}

CallbackGenerator::CallbackGenerator(){};

void CallbackGenerator::insertCallback(const StageCallback& callback)
{
  callback_ = [&callback, callback_ = callback_](moveit::task_constructor::Stage& stage) {
    // member callback first
    if (callback_)
      callback_(stage);

    if (callback)
      callback(stage);
  };
}

void CallbackGenerator::insertStageBefore(moveit::task_constructor::Stage::pointer&& stage_ptr)
{
  auto pp_stage = std::make_shared<std::unique_ptr<moveit::task_constructor::Stage>>(std::move(stage_ptr));

  callback_ = [pp_stage, callback_ = callback_](moveit::task_constructor::Stage& stage) {
    if (callback_)
      callback_(stage);

    if (*pp_stage)
      insertBefore(std::move(*pp_stage), stage, 0);
    else
      ROS_ERROR("Stage not found");
  };
}

void CallbackGenerator::insertStageAfter(moveit::task_constructor::Stage::pointer&& stage_ptr)
{
  auto pp_stage = std::make_shared<std::unique_ptr<moveit::task_constructor::Stage>>(std::move(stage_ptr));

  callback_ = [pp_stage, callback_ = callback_](moveit::task_constructor::Stage& stage) {
    if (*pp_stage)
      insertBefore(std::move(*pp_stage), stage, 1);
    else
      ROS_ERROR("Stage not found");

    if (callback_)
      callback_(stage);
  };
}

StageCallback CallbackGenerator::generateCallback()
{
  return callback_;
}

}  // namespace mtc
