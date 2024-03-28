#include <mimik_task_space/mtc/cartesian_feedback.h>
#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace FillProperty {

void cartesianFeedbackStart(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                            const std::string& pose_topic_name, const std::string& twist_topic_name,
                            const std::string& wrench_topic_name)
{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_START_POSE_TOPIC, pose_topic_name);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_START_TWIST_TOPIC, twist_topic_name);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_START_WRENCH_TOPIC, wrench_topic_name);
}

void cartesianFeedbackStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
}

void cartesianFeedbackGoal(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                           const task_space_feedback::RelativePoseGoal& pose,
                           const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
                           double timeout)

{
  pmap.set(property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_GOAL_POSE, pose);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_GOAL_TWIST, twist);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_GOAL_WRENCH, wrench);
  pmap.set(property_name::cartesian_feedback::CARTESIAN_GOAL_TIMEOUT, timeout);
}
}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer cartesianFeedbackStart(const std::string& stage_name,
                                                                const std::string& controller_id,
                                                                const std::string& pose_topic_name,
                                                                const std::string& twist_topic_name,
                                                                const std::string& wrench_topic_name)

{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::cartesianFeedbackStart(stage->properties(), controller_id, pose_topic_name, twist_topic_name,
                                       wrench_topic_name);

  return stage;
}

moveit::task_constructor::Stage::pointer cartesianFeedbackStop(const std::string& stage_name,
                                                               const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::cartesianFeedbackStop(stage->properties(), controller_id);

  return stage;
}

moveit::task_constructor::Stage::pointer
cartesianFeedbackGoal(const std::string& stage_name, const std::string& controller_id,
                      const task_space_feedback::RelativePoseGoal& pose, const task_space_feedback::TwistGoal& twist,
                      const task_space_feedback::WrenchGoal& wrench, double timeout)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  FillProperty::cartesianFeedbackGoal(stage->properties(), controller_id, pose, twist, wrench, timeout);

  return stage;
}

}  // namespace CreateStage

namespace Setup {

void cartesianFeedbackStart(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                            const std::string& controller_id, const std::string& pose_topic_name,
                            const std::string& twist_topic_name, const std::string& wrench_topic_name)

{
  auto stage = CreateStage::cartesianFeedbackStart(stage_name, controller_id, pose_topic_name, twist_topic_name,
                                                   wrench_topic_name);

  container.add(std::move(stage));
}

void cartesianFeedbackStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                           const std::string& controller_id)
{
  auto stage = CreateStage::cartesianFeedbackStop(stage_name, controller_id);

  container.add(std::move(stage));
}

void cartesianFeedbackGoal(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                           const std::string& controller_id, const task_space_feedback::RelativePoseGoal& pose,
                           const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
                           double timeout)
{
  auto stage = CreateStage::cartesianFeedbackGoal(stage_name, controller_id, pose, twist, wrench, timeout);

  container.add(std::move(stage));
}

}  // namespace Setup

}  // namespace mtc
