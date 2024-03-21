#include <mimik_task_space/mtc/robot_joint_controller.h>

namespace mtc {

namespace FillProperty {

void robotJointController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_name)
{
  pmap.set(property_name::CONTROLLER_NAME, controller_name);
}

}  // namespace FillProperty

namespace CreateStageCallback {

StageCallback robotJointController(const std::string& controller_name)
{
  return [controller_name](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_name + ")");

    FillProperty::robotJointController(stage.properties(), controller_name);
  };
}

}  // namespace CreateStageCallback

}  // namespace mtc
