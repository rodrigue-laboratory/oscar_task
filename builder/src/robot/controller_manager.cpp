#include <oscar/task_builder/robot/controller_manager.h>
#include <oscar/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

namespace oscar {
namespace task_builder {
namespace controller_manager {

void switchController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                      const controller_manager_msgs::SwitchController& switch_controller)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(property_name::CONTROLLER_GOAL, switch_controller);
}

moveit::task_constructor::Stage::pointer
switchController(const std::string& stage_name, const std::string& controller_id,
                 const controller_manager_msgs::SwitchController& switch_controller)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  switchController(stage->properties(), controller_id, switch_controller);

  return stage;
}

}  // namespace controller_manager
}  // namespace task_builder
}  // namespace oscar
