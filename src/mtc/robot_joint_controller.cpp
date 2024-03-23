#include <mimik_task_space/mtc/robot_joint_controller.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace FillProperty {

void robotJointController(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
}

}  // namespace FillProperty

namespace CreateStageCallback {

StageCallback robotJointController(const std::string& controller_id)
{
  return [controller_id](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    FillProperty::robotJointController(stage.properties(), controller_id);
  };
}

}  // namespace CreateStageCallback

}  // namespace mtc
