#ifndef ROBOT_JOINT_CONTROLLER_H_
#define ROBOT_JOINT_CONTROLLER_H_

#include <mimik_task_space/mtc/utils.h>

namespace mtc {

namespace FillProperty {

void robotJointController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

}  // namespace FillProperty

namespace CreateStageCallback {

StageCallback robotJointController(const std::string& controller_id);

}  // namespace CreateStageCallback
}  // namespace mtc
#endif  // ROBOT_JOINT_CONTROLLER_H_
