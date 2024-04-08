#ifndef MTC_PIPETTE_P200_H_
#define MTC_PIPETTE_P200_H_

#include <moveit/task_constructor/task.h>

#include <ros_robotic_tools/PipetteCommand.h>

namespace mtc {
namespace mimik {
namespace pipette_p200 {

constexpr double MAX_SPEED = 0;

/* High-level */
void aspirateVolume(moveit::task_constructor::ContainerBase& mtc_container,
                    moveit::task_constructor::Stage* monitoring_stage,  //
                    const std::string& stage_name,                      //
                    const std::string& robot_controller_name,           //
                    const std::string& tool_controller_name,            //
                    const std::string& from_object_name,                // e.g. "well/A1"
                    const std::string& to_object_name,                  // e.g. "tip/bottom"
                    double offset_position,                             // tip height in the liquid (meters)
                    double tool_volume,                                 //
                    double tool_speed,                                  //
                    std::size_t tool_back_and_forth = 0);

namespace tool {
/* Pipette Command */
void setCommand(moveit::task_constructor::ContainerBase& mtc_container, const std::string& stage_name,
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

}  // namespace tool
}  // namespace pipette_p200
}  // namespace mimik
}  // namespace mtc
#endif  // MTC_PIPETTE_P200_H_
