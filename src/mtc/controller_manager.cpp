#include <mimik_task_space/mtc/controller_manager.h>
#include <mimik_task_space/mtc/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

namespace mtc {

namespace {

void fillStageProperty(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                       const controller_manager_msgs::SwitchController& switch_controller)
{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(property_name::CONTROLLER_GOAL_NAME, switch_controller);
}

}  // namespace

namespace CreateStage {

moveit::task_constructor::Stage::pointer
controllerManagerSwitch(const std::string& stage_name, const std::string& controller_id,
                        const controller_manager_msgs::SwitchController& switch_controller)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  fillStageProperty(stage->properties(), controller_id, switch_controller);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

}  // namespace Setup

namespace CreateStageCallback {

}  // namespace CreateStageCallback

}  // namespace mtc
