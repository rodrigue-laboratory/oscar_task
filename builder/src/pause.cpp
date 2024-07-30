#include <mimik/task_builder/pause.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
using namespace moveit::task_constructor;

namespace mimik {
namespace task_builder {
namespace pause {

void setPause(moveit::task_constructor::ContainerBase& container, const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("pause");
  stage->properties().set(property_name::CONTROLLER_ID, controller_id);

  container.add(std::move(stage));
}

}  // namespace pause
}  // namespace task_builder
}  // namespace mimik
