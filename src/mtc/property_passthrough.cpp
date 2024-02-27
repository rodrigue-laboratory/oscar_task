#include <mimik_task_space/mtc/property_passthrough.h>

#include <moveit/planning_scene/planning_scene.h>

namespace moveit {
namespace task_constructor {
namespace stages {

PropertyPassThrough::PropertyPassThrough(const std::string& name) : PropagatingEitherWay(name)
{
}

void PropertyPassThrough::computeForward(const InterfaceState& from)
{
  planning_scene::PlanningScenePtr to = from.scene()->diff();
  sendForward(from, InterfaceState(to), SubTrajectory());
}

void PropertyPassThrough::computeBackward(const InterfaceState& to)
{
  planning_scene::PlanningScenePtr from = to.scene()->diff();
  sendBackward(InterfaceState(from), to, SubTrajectory());
}

}  // namespace stages
}  // namespace task_constructor
}  // namespace moveit
