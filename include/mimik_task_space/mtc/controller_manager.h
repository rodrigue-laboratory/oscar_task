#ifndef CONTROLLER_MANAGER_H_
#define CONTROLLER_MANAGER_H_

#include <mimik_task_space/mtc/utils.h>
#include <moveit/task_constructor/stage.h>

#include <controller_manager_msgs/SwitchController.h>

namespace mtc {

namespace CreateStage {

moveit::task_constructor::Stage::pointer
controllerManagerSwitch(const std::string& stage_name, const std::string& controller_name,
                        const controller_manager_msgs::SwitchController& switch_controller);

}  // namespace CreateStage

namespace Setup {

}  // namespace Setup

namespace CreateStageCallback {

}

}  // namespace mtc
#endif  // CONTROLLER_MANAGER_H_
