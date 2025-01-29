#include <mimik/task_builder/pause.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
using namespace moveit::task_constructor;

namespace mimik {
namespace task_builder {
namespace pause {

void setPause(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
}

moveit::task_constructor::Stage::pointer setPause(const std::string& stage_name, const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  setPause(stage->properties(), controller_id);

  return stage;
}

void setPause(moveit::task_constructor::ContainerBase& container, const std::string& controller_id)
{
  auto stage = setPause("execution pause", controller_id);
  container.add(std::move(stage));
}

}  // namespace pause
}  // namespace task_builder
}  // namespace mimik
