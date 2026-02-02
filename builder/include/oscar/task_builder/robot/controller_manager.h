#pragma once

#include <oscar/task_builder/stage_wrapper.h>
#include <moveit/task_constructor/stage.h>

#include <controller_manager_msgs/SwitchController.h>

namespace oscar {
namespace task_builder {
namespace controller_manager {

void switchController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                      const controller_manager_msgs::SwitchController& switch_controller);

moveit::task_constructor::Stage::pointer
switchController(const std::string& stage_name, const std::string& controller_id,
                 const controller_manager_msgs::SwitchController& switch_controller);

}  // namespace controller_manager
}  // namespace task_builder
}  // namespace oscar
