#include <mimik_task_space/mtc/cartesian_feedback.h>
#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace {
void fillStageProperty(moveit::task_constructor::PropertyMap& pmap, const std::string controller_id,
                       const geometry_msgs::Wrench& target_wrench, double timeout)
{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set("controller_target_wrench", target_wrench);
  pmap.set("controller_timeout", timeout);
}
}  // namespace

namespace CreateStage {

moveit::task_constructor::Stage::pointer waitUntilCartesianGoalIsReached(const std::string& stage_name,
                                                                         const std::string& controller_id,
                                                                         const geometry_msgs::Wrench& target_wrench,
                                                                         double timeout)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  fillStageProperty(stage->properties(), controller_id, target_wrench, timeout);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

void waitUntilCartesianGoalIsReached(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                                     const std::string& controller_id, const geometry_msgs::Wrench& target_wrench,
                                     double timeout)
{
  auto stage = CreateStage::waitUntilCartesianGoalIsReached(stage_name, controller_id, target_wrench, timeout);

  container.add(std::move(stage));
}

}  // namespace Setup

}  // namespace mtc
