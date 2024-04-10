#pragma once

#include <moveit/task_constructor/container.h>

#include <ros_robotic_tools/PipetteCommand.h>

namespace mimik {
namespace task_builder {
namespace mimik {
namespace pipette_p200 {

constexpr double MAX_SPEED = 0;

/* Pipette Command */
void sendCommand(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                 const std::string& controller_name, const ros_robotic_tools::PipetteCommand& command);

// helpers function
void aspirateVolume(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth = 0);
void dispenseVolume(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth = 0);

void ejectTip(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
              const std::string& controller_name);

void moveToFirstStop(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                     const std::string& controller_name, double speed = MAX_SPEED, double upward_volume_offset = 0);

void moveToSecondStop(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                      const std::string& controller_name, double speed = MAX_SPEED);

}  // namespace pipette_p200
}  // namespace mimik
}  // namespace task_builder
}  // namespace mimik
