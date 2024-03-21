#ifndef ROBOT_JOINT_CONTROLLER_H_
#define ROBOT_JOINT_CONTROLLER_H_

#include <mimik_task_space/mtc/utils.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace FillProperty {

void robotJointController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_name);

}  // namespace FillProperty

namespace CreateStageCallback {

StageCallback robotJointController(const std::string& controller_name);

}  // namespace CreateStageCallback
}  // namespace mtc
#endif  // ROBOT_JOINT_CONTROLLER_H_
