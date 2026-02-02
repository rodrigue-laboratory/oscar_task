#pragma once

#include <moveit/task_constructor/stage.h>

#include <ur_msgs/SetIORequest.h>
#include <ur_msgs/SetSpeedSliderFractionRequest.h>
#include <oscar_task_msgs/Payload.h>

namespace oscar {
namespace task_builder {
namespace ur_robot_controllers {

constexpr char IO_REQUEST[] = "io_request";
constexpr char PAYLOAD_INERTIAS[] = "payload";
constexpr char SPEED_SLIDER_FRACTION_REQUEST[] = "speed_slider_fraction_request";

enum class PayloadOperation : bool
{
  ADD,
  SUBSTRACT
};

void setIO(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
           const ur_msgs::SetIORequest& request);

void setPayload(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                const oscar_task_msgs::Payload& payload);

void setSpeedSliderFraction(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                            const ur_msgs::SetSpeedSliderFractionRequest& request);

moveit::task_constructor::Stage::pointer setIO(const std::string& stage_name, const std::string& controller_id,
                                               const ur_msgs::SetIORequest& request);

moveit::task_constructor::Stage::pointer setPayload(const std::string& stage_name, const std::string& controller_id,
                                                    const oscar_task_msgs::Payload& payload);

moveit::task_constructor::Stage::pointer setSpeedSliderFraction(const std::string& stage_name,
                                                                const std::string& controller_id,
                                                                const ur_msgs::SetSpeedSliderFractionRequest& request);

void setIO(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
           const std::string& controller_id, const ur_msgs::SetIORequest& request);

void setPayload(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_id, const oscar_task_msgs::Payload& payload);

void setSpeedSliderFraction(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                            const std::string& controller_id, const ur_msgs::SetSpeedSliderFractionRequest& request);

}  // namespace ur_robot_controllers
}  // namespace task_builder
}  // namespace oscar
