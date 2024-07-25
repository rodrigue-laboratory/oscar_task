#include <mimik/task_builder/timeout.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
using namespace moveit::task_constructor;

namespace mimik {
namespace task_builder {
namespace timeout {

void setTimeout(moveit::task_constructor::ContainerBase& container, const std::string& controller_id, double timeout)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("timeout");
  stage->properties().set(property_name::CONTROLLER_ID, controller_id);
  stage->properties().set(TIMEOUT, timeout);

  container.add(std::move(stage));
}

}  // namespace timeout
}  // namespace task_builder
}  // namespace mimik
