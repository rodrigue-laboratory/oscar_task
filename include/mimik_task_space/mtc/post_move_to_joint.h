#ifndef POST_MOVE_TO_JOINT_H_
#define POST_MOVE_TO_JOINT_H_

#include <mimik_task_space/mtc/utils.h>
#include <mimik_task_space/CartesianPDGains.h>

#include <moveit/task_constructor/stage.h>

namespace mtc {

namespace property_name {
namespace post_move_to_joint {

constexpr char GROUP_NAME[] = "controller_group_name";
constexpr char MAX_DISTANCE[] = "controller_max_distance";

}  // namespace post_move_to_joint

}  // namespace property_name

namespace FillProperty {

/// Add to callback
void postMoveToJointEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                                  const std::string& group_name, double max_distance);

}  // namespace FillProperty

namespace CreateStage {

// WARNING Should be left empty

}  // namespace CreateStage

namespace Setup {

// WARNING Should be left empty

}  // namespace Setup

namespace CreateStageCallback {

StageCallback postMoveToJointEndTrajectory(const std::string& controller_id, const std::string& group_name,
                                           double max_distance);

}

}  // namespace mtc

#endif  // POST_MOVE_TO_JOINT_H_
