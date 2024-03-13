#ifndef INSERT_OBJECT_H_
#define INSERT_OBJECT_H_

#include <moveit/task_constructor/task.h>

namespace mtc {

void insertObject(
    moveit::task_constructor::ContainerBase& mtc_container,                         //
    moveit::task_constructor::Stage* monitoring_stage_ptr,                          //
    std::unique_ptr<moveit::task_constructor::ContainerBase> release_sequence_ptr,  // Optionnal, e.g. gripper open
    const moveit::core::JointModelGroup& jmg,
    const std::string& stage_name,                                            //
    const std::string& from_object_name,                                      //
    const std::string& to_object_name,                                        //
    const std::string& group_name,                                            //
    const std::string& eef_name,                                              //
    const std::string& insertion_offset_link,                                 //
    const Eigen::Isometry3d& insertion_offset,                                //
    double angle_delta,                                                       //
    double pre_insert_distance,                                               //
    std::vector<std::pair<std::string, std::string>>& allow_collision_names,  //
    std::vector<std::pair<std::string, std::string>>& attached_object_names,  //
    const std::string& controller_name);

}  // namespace mtc

#endif  // INSERT_OBJECT_H_
