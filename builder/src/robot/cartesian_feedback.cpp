#include <mimik/task_builder/robot/cartesian_feedback.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

namespace mimik {
namespace task_builder {
namespace cartesian_feedback {

void startFeedback(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                   const std::string& pose_topic_name, const std::string& twist_topic_name,
                   const std::string& wrench_topic_name)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_START_POSE_TOPIC, pose_topic_name);
  pmap.set(CARTESIAN_START_TWIST_TOPIC, twist_topic_name);
  pmap.set(CARTESIAN_START_WRENCH_TOPIC, wrench_topic_name);
}

void stopFeedback(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
}

void sendGoal(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
              const task_space_feedback::RelativePoseGoal& pose, const task_space_feedback::TwistGoal& twist,
              const task_space_feedback::WrenchGoal& wrench, double timeout)

{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(CARTESIAN_GOAL_POSE, pose);
  pmap.set(CARTESIAN_GOAL_TWIST, twist);
  pmap.set(CARTESIAN_GOAL_WRENCH, wrench);
  pmap.set(CARTESIAN_GOAL_TIMEOUT, timeout);
}

moveit::task_constructor::Stage::pointer startFeedback(const std::string& stage_name, const std::string& controller_id,
                                                       const std::string& pose_topic_name,
                                                       const std::string& twist_topic_name,
                                                       const std::string& wrench_topic_name)

{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  startFeedback(stage->properties(), controller_id, pose_topic_name, twist_topic_name, wrench_topic_name);

  return stage;
}

moveit::task_constructor::Stage::pointer stopFeedback(const std::string& stage_name, const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  stopFeedback(stage->properties(), controller_id);

  return stage;
}

moveit::task_constructor::Stage::pointer sendGoal(const std::string& stage_name, const std::string& controller_id,
                                                  const task_space_feedback::RelativePoseGoal& pose,
                                                  const task_space_feedback::TwistGoal& twist,
                                                  const task_space_feedback::WrenchGoal& wrench, double timeout)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  sendGoal(stage->properties(), controller_id, pose, twist, wrench, timeout);

  return stage;
}

void startFeedback(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                   const std::string& controller_id, const std::string& pose_topic_name,
                   const std::string& twist_topic_name, const std::string& wrench_topic_name)

{
  auto stage = startFeedback(stage_name, controller_id, pose_topic_name, twist_topic_name, wrench_topic_name);

  container.add(std::move(stage));
}

void stopFeedback(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                  const std::string& controller_id)
{
  auto stage = stopFeedback(stage_name, controller_id);

  container.add(std::move(stage));
}

void sendGoal(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
              const std::string& controller_id, const task_space_feedback::RelativePoseGoal& pose,
              const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
              double timeout)
{
  auto stage = sendGoal(stage_name, controller_id, pose, twist, wrench, timeout);

  container.add(std::move(stage));
}

}  // namespace cartesian_feedback
}  // namespace task_builder
}  // namespace mimik
