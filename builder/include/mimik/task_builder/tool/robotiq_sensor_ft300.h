#pragma once

#include <mimik/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/task.h>

#include <robotiq_ft_sensor/sensor_accessorRequest.h>

namespace mimik {
namespace task_builder {
namespace robotiq {
namespace sensor_ft300 {

void sendCommand(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                 const robotiq_ft_sensor::sensor_accessorRequest& msg);
void tareSensor(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

moveit::task_constructor::Stage::pointer sendCommand(const std::string& stage_name, const std::string& controller_id,
                                                     const robotiq_ft_sensor::sensor_accessorRequest& msg);
moveit::task_constructor::Stage::pointer tareSensor(const std::string& stage_name, const std::string& controller_id);

void sendCommand(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                 const std::string& controller_id, const robotiq_ft_sensor::sensor_accessorRequest& msg);
void tareSensor(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id);

StageCallback sendCommand(const std::string& controller_id, const robotiq_ft_sensor::sensor_accessorRequest& msg);
StageCallback tareSensor(const std::string& controller_id);

}  // namespace sensor_ft300
}  // namespace robotiq
}  // namespace task_builder
}  // namespace mimik
