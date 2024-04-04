#include <mimik_task_space/mtc/post_move_to_joint.h>

#include <mimik_task_space/mtc/property_names.h>

namespace mtc {

namespace FillProperty {

void postMoveToJointEndTrajectory(moveit::task_constructor::PropertyMap& pmap, const std::string& controller_id,
                                  const std::string& group_name, double max_distance)
{
  pmap.set(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
  pmap.set(mtc::property_name::post_move_to_joint::GROUP_NAME, group_name);
  pmap.set(mtc::property_name::post_move_to_joint::MAX_DISTANCE, max_distance);
}

}  // namespace FillProperty

namespace CreateStageCallback {

StageCallback postMoveToJointEndTrajectory(const std::string& controller_id, const std::string& group_name,
                                           double max_distance)
{
  return [controller_id, group_name, max_distance](moveit::task_constructor::Stage& stage) {
    auto& p = stage.properties();

    stage.setName(stage.name() + " (Post Move To Joint End Trajectory");

    FillProperty::postMoveToJointEndTrajectory(p, controller_id, group_name, max_distance);
  };
}

}  // namespace CreateStageCallback

}  // namespace mtc
