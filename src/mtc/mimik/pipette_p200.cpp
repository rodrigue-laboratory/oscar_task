#include <mimik_task_space/mtc/mimik/mtc_pipette_p200.h>

#include <moveit/task_constructor/stages/property_passthrough.h>

namespace mtc {
namespace mimik {
namespace pipette_p200 {

constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";
constexpr char CONTROLLER_GOAL_NAME_PROPERTY[] = "controller_goal";

void setCommand(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_name, const ros_robotic_tools::PipetteCommand& command)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::PropertyPassThrough>(stage_name);

  stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);
  stage->setProperty(CONTROLLER_GOAL_NAME_PROPERTY, command);

  container.add(std::move(stage));
}

void aspirateVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_ASPIRATE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  setCommand(container, stage_name, controller_name, command);
}

void dispenseVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_DISPENSE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  setCommand(container, stage_name, controller_name, command);
}

void ejectTip(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
              const std::string& controller_name, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_EJECT;
  command.velocity = speed;

  setCommand(container, stage_name, controller_name, command);
}

void moveToFirstStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                     const std::string& controller_name, double speed, double upward_volume_offset)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_1ST_STOP;
  command.velocity = speed;
  command.volume = upward_volume_offset;

  setCommand(container, stage_name, controller_name, command);
}

void moveToSecondStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                      const std::string& controller_name, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_1ST_STOP;
  command.velocity = speed;

  setCommand(container, stage_name, controller_name, command);
}

}  // namespace pipette_p200
}  // namespace mimik
}  // namespace mtc
