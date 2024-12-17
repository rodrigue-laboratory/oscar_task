#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/property_names.h>

#include <moveit/task_constructor/stages/noop.h>

namespace mimik {
namespace task_builder {
namespace pipette_p200 {

void sendCommand(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                 const ros_robotic_tools::PipetteCommand& command)
{
  pmap.set(property_name::CONTROLLER_ID, controller_id);
  pmap.set(property_name::CONTROLLER_GOAL, command);
}

void aspirateVolume(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double volume,
                    double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_ASPIRATE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  sendCommand(pmap, controller_id, command);
}

void dispenseVolume(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double volume,
                    double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_DISPENSE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  sendCommand(pmap, controller_id, command);
}

void ejectTip(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_EJECT;
  command.velocity = speed;

  sendCommand(pmap, controller_id, command);
}

void moveToFirstStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                     double upward_volume_offset, double speed)

{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_1ST_STOP;
  command.velocity = speed;
  command.volume = upward_volume_offset;

  sendCommand(pmap, controller_id, command);
}

void moveToSecondStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_2ND_STOP;
  command.velocity = speed;

  sendCommand(pmap, controller_id, command);
}

void setCommand(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const ros_robotic_tools::PipetteCommand& command)
{
  auto stage = sendCommand(stage_name, controller_id, command);

  container.add(std::move(stage));
}

void aspirateVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_id, double volume, double speed, std::size_t back_and_forth)
{
  auto stage = aspirateVolume(stage_name, controller_id, volume, speed, back_and_forth);

  container.add(std::move(stage));
}

void dispenseVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_id, double volume, double speed, std::size_t back_and_forth)
{
  auto stage = dispenseVolume(stage_name, controller_id, volume, speed, back_and_forth);

  container.add(std::move(stage));
}

void ejectTip(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
              const std::string& controller_id, double speed)
{
  auto stage = ejectTip(stage_name, controller_id, speed);
  container.add(std::move(stage));
}

void moveToFirstStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                     const std::string& controller_id, double upward_volume_offset, double speed)

{
  auto stage = moveToFirstStop(stage_name, controller_id, upward_volume_offset, speed);
  container.add(std::move(stage));
}

void moveToSecondStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                      const std::string& controller_id, double speed)
{
  auto stage = moveToSecondStop(stage_name, controller_id, speed);
  container.add(std::move(stage));
}

moveit::task_constructor::Stage::pointer
sendCommand(const std::string& stage_name, const std::vector<moveit_task_constructor_msgs::Property>& properties)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  stage->properties().fromMsgs(properties);
  return stage;
}

moveit::task_constructor::Stage::pointer sendCommand(const std::string& stage_name, const std::string& controller_id,
                                                     const ros_robotic_tools::PipetteCommand& command)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  sendCommand(stage->properties(), controller_id, command);
  return stage;
}

moveit::task_constructor::Stage::pointer aspirateVolume(const std::string& stage_name, const std::string& controller_id,
                                                        double volume, double speed, std::size_t back_and_forth)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  aspirateVolume(stage->properties(), controller_id, volume, speed, back_and_forth);
  return stage;
}

moveit::task_constructor::Stage::pointer dispenseVolume(const std::string& stage_name, const std::string& controller_id,
                                                        double volume, double speed, std::size_t back_and_forth)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  dispenseVolume(stage->properties(), controller_id, volume, speed, back_and_forth);
  return stage;
}

moveit::task_constructor::Stage::pointer ejectTip(const std::string& stage_name, const std::string& controller_id,
                                                  double speed)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  ejectTip(stage->properties(), controller_id, speed);
  return stage;
}

moveit::task_constructor::Stage::pointer moveToFirstStop(const std::string& stage_name,
                                                         const std::string& controller_id, double upward_volume_offset,
                                                         double speed)

{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  moveToFirstStop(stage->properties(), controller_id, upward_volume_offset, speed);
  return stage;
}

moveit::task_constructor::Stage::pointer moveToSecondStop(const std::string& stage_name,
                                                          const std::string& controller_id, double speed)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);
  moveToSecondStop(stage->properties(), controller_id, speed);
  return stage;
}

}  // namespace pipette_p200
}  // namespace task_builder
}  // namespace mimik
