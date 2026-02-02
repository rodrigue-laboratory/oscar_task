#include <oscar/task_builder/tool/robotiq_sensor_ft300.h>
#include <oscar/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/container.h>

namespace oscar {
namespace task_builder {
namespace robotiq {
namespace sensor_ft300 {

void sendCommand(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                 const robotiq_ft_sensor::sensor_accessorRequest& msg)

{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(property_name::CONTROLLER_GOAL, msg);
}

void tareSensor(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id)

{
  robotiq_ft_sensor::sensor_accessorRequest msg;
  msg.command_id = msg.COMMAND_SET_ZERO;

  sendCommand(pmap, controller_id, msg);
}

moveit::task_constructor::Stage::pointer sendCommand(const std::string& stage_name, const std::string& controller_id,
                                                     const robotiq_ft_sensor::sensor_accessorRequest& msg)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  sendCommand(stage->properties(), controller_id, msg);
  return stage;
}

moveit::task_constructor::Stage::pointer tareSensor(const std::string& stage_name, const std::string& controller_id)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  tareSensor(stage->properties(), controller_id);
  return stage;
}

void sendCommand(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                 const std::string& controller_id, const robotiq_ft_sensor::sensor_accessorRequest& msg)
{
  auto stage = sendCommand(stage_name, controller_id, msg);
  container.add(std::move(stage));
}

void tareSensor(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id)
{
  auto stage = tareSensor(stage_name, controller_id);
  container.add(std::move(stage));
}

StageCallback sendCommand(const std::string& controller_id, const robotiq_ft_sensor::sensor_accessorRequest& msg)
{
  return [controller_id, msg](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    sendCommand(stage.properties(), controller_id, msg);
  };
}

StageCallback tareSensor(const std::string& controller_id)
{
  return [controller_id](moveit::task_constructor::Stage& stage) {
    // append controller name to stage name
    stage.setName(stage.name() + " (" + controller_id + ")");

    tareSensor(stage.properties(), controller_id);
  };
}

}  // namespace sensor_ft300
}  // namespace robotiq
}  // namespace task_builder
}  // namespace oscar
