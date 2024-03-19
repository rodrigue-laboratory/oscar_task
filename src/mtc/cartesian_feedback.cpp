#include <mimik_task_space/mtc/cartesian_feedback.h>
#include <moveit/task_constructor/stages/noop.h>

namespace mtc {

namespace {
void fillStageProperty(moveit::task_constructor::PropertyMap& pmap, const std::string controller_name,
                       const geometry_msgs::Wrench& target_wrench, double timeout)
{
  pmap.set("controller_name", controller_name);
  pmap.set("controller_target_wrench", target_wrench);
  pmap.set("controller_timeout", timeout);
}
}  // namespace

namespace CreateStage {

moveit::task_constructor::Stage::pointer waitUntilCartesianGoalIsReached(const std::string& controller_name,
                                                                         const geometry_msgs::Wrench& target_wrench,
                                                                         double timeout)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("fzi-execute-cartesian-force-controller");
  fillStageProperty(stage->properties(), controller_name, target_wrench, timeout);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

void waitUntilCartesianGoalIsReached(moveit::task_constructor::ContainerBase& container,
                                     const std::string& controller_name, const geometry_msgs::Wrench& target_wrench,
                                     double timeout)
{
  auto stage = CreateStage::waitUntilCartesianGoalIsReached(controller_name, target_wrench, timeout);
}

}  // namespace Setup

}  // namespace mtc
