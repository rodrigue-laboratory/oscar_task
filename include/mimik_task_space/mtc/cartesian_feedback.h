#ifndef CARTESIAN_FEEDBACK_H_
#define CARTESIAN_FEEDBACK_H_

#include <moveit/task_constructor/stage.h>
#include <geometry_msgs/Wrench.h>

#include <task_space_feedback/RelativePoseGoal.h>
#include <task_space_feedback/TwistGoal.h>
#include <task_space_feedback/WrenchGoal.h>

namespace mtc {

namespace property_name {
namespace cartesian_feedback {

constexpr char CARTESIAN_GOAL_POSE[] = "controller_goal_pose";
constexpr char CARTESIAN_GOAL_TWIST[] = "controller_goal_twist";
constexpr char CARTESIAN_GOAL_WRENCH[] = "controller_goal_wrench";
constexpr char CARTESIAN_GOAL_TIMEOUT[] = "controller_timeout";

constexpr char CARTESIAN_START_POSE_TOPIC[] = "controller_start_pose_topic";
constexpr char CARTESIAN_START_TWIST_TOPIC[] = "controller_start_twist_topic";
constexpr char CARTESIAN_START_WRENCH_TOPIC[] = "controller_start_wrench_topic";

}  // namespace cartesian_feedback
}  // namespace property_name

namespace FillProperty {

void cartesianFeedbackStart(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                            const std::string& pose_topic_name, const std::string& twist_topic_name,
                            const std::string& wrench_topic_name);

void cartesianFeedbackStop(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id);

void cartesianFeedbackGoal(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                           const task_space_feedback::RelativePoseGoal& pose,
                           const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
                           double timeout);
}  // namespace FillProperty

namespace CreateStage {

moveit::task_constructor::Stage::pointer cartesianFeedbackStart(const std::string& stage_name,
                                                                const std::string& controller_id,
                                                                const std::string& pose_topic_name,
                                                                const std::string& twist_topic_name,
                                                                const std::string& wrench_topic_name);

moveit::task_constructor::Stage::pointer cartesianFeedbackStop(const std::string& stage_name,
                                                               const std::string& controller_id);

/* @brief Wait (blocking) until the target wrench or timeout is reached
 *
 * @param controller_id Name of the controller.
 * @param target_wrench Wait until desired wrench is reached, skip if target is 0.
 * @param timeout       Timeout in seconds.
 */
moveit::task_constructor::Stage::pointer
cartesianFeedbackGoal(const std::string& stage_name, const std::string& controller_id,
                      const task_space_feedback::RelativePoseGoal& pose, const task_space_feedback::TwistGoal& twist,
                      const task_space_feedback::WrenchGoal& wrench, double timeout);

}  // namespace CreateStage

namespace Setup {

void cartesianFeedbackStart(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                            const std::string& controller_id, const std::string& pose_topic_name,
                            const std::string& twist_topic_name, const std::string& wrench_topic_name);

void cartesianFeedbackStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                           const std::string controller_id);

void cartesianFeedbackGoal(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                           const std::string& controller_id, const task_space_feedback::RelativePoseGoal& pose,
                           const task_space_feedback::TwistGoal& twist, const task_space_feedback::WrenchGoal& wrench,
                           double timeout);

}  // namespace Setup

}  // namespace mtc

#endif  // CARTESIAN_FEEDBACK_H_
