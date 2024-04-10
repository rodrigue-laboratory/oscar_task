#include <mimik/task_builder/robot/passthrough_controllers.h>

#include <mimik/task_builder/property_names.h>

namespace mimik {
namespace task_builder {
namespace passthrough_controllers {

void executeTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
}

StageCallback executeTrajectory(const std::string& controller_id)
{
  return [controller_id](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    executeTrajectory(stage.properties(), controller_id);
  };
}

}  // namespace passthrough_controllers
}  // namespace task_builder
}  // namespace mimik
