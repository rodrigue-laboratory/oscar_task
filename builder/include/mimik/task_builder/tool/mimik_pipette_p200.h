#pragma once

#include <moveit/task_constructor/container.h>

#include <ros_robotic_tools/PipetteCommand.h>

namespace mimik {
namespace task_builder {
namespace pipette_p200 {

constexpr double MAX_SPEED = 0;

/// Setup PropertyMap
void sendCommand(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                 const ros_robotic_tools::PipetteCommand& command);

void aspirateVolume(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double volume,
                    double speed, std::size_t back_and_forth);

void dispenseVolume(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double volume,
                    double speed, std::size_t back_and_forth = 0);

void ejectTip(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id, double speed);

void moveToFirstStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                     double upward_volume_offset, double speed = MAX_SPEED);

void moveToSecondStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                      double speed = MAX_SPEED);

/// Setup Container
void sendCommand(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                 const std::string& controller_id, const ros_robotic_tools::PipetteCommand& command);

void aspirateVolume(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                    const std::string& controller_id, double volume, double speed, std::size_t back_and_forth = 0);
void dispenseVolume(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                    const std::string& controller_id, double volume, double speed, std::size_t back_and_forth = 0);

void ejectTip(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
              const std::string& controller_id, double speed);

void moveToFirstStop(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                     const std::string& controller_id, double upward_volume_offset, double speed = MAX_SPEED);

void moveToSecondStop(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
                      const std::string& controller_id, double speed = MAX_SPEED);

/// Create Stage
moveit::task_constructor::Stage::pointer sendCommand(const std::string& stage_name,
                                                     const std::vector<moveit_task_constructor_msgs::Property>&);

moveit::task_constructor::Stage::pointer sendCommand(const std::string& stage_name, const std::string& controller_id,
                                                     const ros_robotic_tools::PipetteCommand& command);

moveit::task_constructor::Stage::pointer aspirateVolume(const std::string& stage_name, const std::string& controller_id,
                                                        double volume, double speed, std::size_t back_and_forth = 0);
moveit::task_constructor::Stage::pointer dispenseVolume(const std::string& stage_name, const std::string& controller_id,
                                                        double volume, double speed, std::size_t back_and_forth = 0);

moveit::task_constructor::Stage::pointer ejectTip(const std::string& stage_name, const std::string& controller_id,
                                                  double speed);

moveit::task_constructor::Stage::pointer moveToFirstStop(const std::string& stage_name,
                                                         const std::string& controller_id, double upward_volume_offset,
                                                         double speed = MAX_SPEED);

moveit::task_constructor::Stage::pointer moveToSecondStop(const std::string& stage_name,
                                                          const std::string& controller_id, double speed = MAX_SPEED);

}  // namespace pipette_p200
}  // namespace task_builder
}  // namespace mimik
