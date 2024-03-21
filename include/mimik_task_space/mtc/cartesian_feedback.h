#ifndef CARTESIAN_FEEDBACK_H_
#define CARTESIAN_FEEDBACK_H_

#include <moveit/task_constructor/stage.h>
#include <geometry_msgs/Wrench.h>

namespace mtc {

namespace CreateStage {

/* @brief Wait (blocking) until the target wrench or timeout is reached
 *
 * @param controller_name Name of the controller.
 * @param target_wrench   Wait until desired wrench is reached, skip if target is 0.
 * @param timeout         Timeout in seconds.
 */
moveit::task_constructor::Stage::pointer waitUntilCartesianGoalIsReached(const std::string& stage_name,
                                                                         const std::string& controller_name,
                                                                         const geometry_msgs::Wrench& target_wrench,
                                                                         double timeout);

}  // namespace CreateStage

namespace Setup {

void waitUntilCartesianGoalIsReached(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                                     const std::string& controller_name, const geometry_msgs::Wrench& target_wrench,
                                     double timeout);

}  // namespace Setup

}  // namespace mtc

#endif  // CARTESIAN_FEEDBACK_H_
