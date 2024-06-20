#include <mimik/task_builder/robot/ur_robot_controllers.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

namespace mimik {
namespace task_builder {
namespace ur_robot_controllers {

void setIO(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
           const ur_msgs::SetIORequest& request)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(IO_REQUEST, request);
}

void setPayload(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                const std::vector<geometry_msgs::InertiaStamped>& inertias, PayloadOperation op)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(PAYLOAD_INERTIAS, inertias);
  pmap.set(PAYLOAD_OPERATION, op);
}

void setSpeedSliderFraction(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                            const ur_msgs::SetSpeedSliderFractionRequest& request)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(SPEED_SLIDER_FRACTION_REQUEST, request);
}

moveit::task_constructor::Stage::pointer setIO(const std::string& stage_name, const std::string& controller_id,
                                               const ur_msgs::SetIORequest& request)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  setIO(stage->properties(), controller_id, request);

  return stage;
}

moveit::task_constructor::Stage::pointer setPayload(const std::string& stage_name, const std::string& controller_id,
                                                    const std::vector<geometry_msgs::InertiaStamped>& inertias,
                                                    PayloadOperation op)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  setPayload(stage->properties(), controller_id, inertias, op);

  return stage;
}

moveit::task_constructor::Stage::pointer setSpeedSliderFraction(const std::string& stage_name,
                                                                const std::string& controller_id,
                                                                const ur_msgs::SetSpeedSliderFractionRequest& request)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  setSpeedSliderFraction(stage->properties(), controller_id, request);

  return stage;
}

void setIO(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
           const std::string& controller_id, const ur_msgs::SetIORequest& request)
{
  auto stage = setIO(stage_name, controller_id, request);

  container.add(std::move(stage));
}
void setPayload(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const std::vector<geometry_msgs::InertiaStamped>& inertias,
                PayloadOperation op)
{
  auto stage = setPayload(stage_name, controller_id, inertias, op);

  container.add(std::move(stage));
}
void setSpeedSliderFraction(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                            const std::string& controller_id, const ur_msgs::SetSpeedSliderFractionRequest& request)
{
  auto stage = setSpeedSliderFraction(stage_name, controller_id, request);

  container.add(std::move(stage));
}

}  // namespace ur_robot_controllers
}  // namespace task_builder
}  // namespace mimik
