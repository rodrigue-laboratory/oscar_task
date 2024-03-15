#ifndef APPROACH_RETREAT_H_
#define APPROACH_RETREAT_H_

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

namespace mtc {

using StagePropertyCallback = std::function<void(moveit::task_constructor::PropertyMap&)>;

/**
 * @brief Fill the MTC container with the Approach stage/container sequence/s
 *
 * TODO add schematic of task
 *
 * @param container                  The task construction which will be inserted into.
 * @param monitoring_stage_ptr       Hook into successful initial-phase solutions.
 * @param pre_approach_container_ptr Optional container inserted before the move to approach stage.
 * @param solver                     Planner interface used for the task.
 * @param stage_name                 Name given to the container task.
 * @param group_name                 Name of planning group.
 * @param eef_name
 * @param from_object                Robot link, attached collision object/subframe.
 * @param to_object                  Robot link, collision object/subframe.
 * @param object_offset              Pose offset wrt. `to_object`.
 * @param angle_delta                Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param pre_approach_distance      Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param approach_min_distance      Minimum distance to move.
 * @param approach_max_distance      Maximum distance to move.
 * @param move_to_pre_approach_cb    Callback for adding/modyfing this stage properties.
 * @param move_to_approach_cb        Callback for adding/modyfing this stage properties.
 */
void approach(moveit::task_constructor::ContainerBase& container,                     //
              moveit::task_constructor::Stage* monitoring_stage_ptr,                  //
              moveit::task_constructor::Stage::pointer&& pre_approach_container_ptr,  //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,          //
              const std::string& stage_name,                                          //
              const std::string& group_name,                                          //
              const std::string& eef_name,                                            //
              const std::string& from_object,                                         //
              const std::string& to_object,                                           //
              const Eigen::Isometry3d& object_offset,                                 //
              double angle_delta,                                                     //
              double pre_approach_distance,                                           //
              double approach_min_distance,                                           //
              double approach_max_distance,                                           //
              const StagePropertyCallback& move_to_pre_approach_cb = nullptr,         //
              const StagePropertyCallback& move_to_approach_cb = nullptr);            //

void retreat(moveit::task_constructor::ContainerBase& mtc_container,  //
             moveit::task_constructor::Stage* monitoring_stage_ptr,   //
             std::unique_ptr<moveit::task_constructor::ContainerBase>
                 post_approach_sequence_ptr,  // Optionnal, e.g. gripper open
             const moveit::core::JointModelGroup& jmg,
             const std::string& stage_name,                                            //
             const std::string& from_object_name,                                      //
             const std::string& to_object_name,                                        //
             const std::string& group_name,                                            //
             const std::string& eef_name,                                              //
             const std::string& approach_offset_link,                                  //
             const Eigen::Isometry3d& approach_offset,                                 //
             double angle_delta,                                                       //
             double pre_approach_distance,                                             //
             std::vector<std::pair<std::string, std::string>>& allow_collision_names,  //
             const std::string& controller_name);

void approachRetreat(moveit::task_constructor::ContainerBase& mtc_container,  //
                     moveit::task_constructor::Stage* monitoring_stage_ptr,   //
                     std::unique_ptr<moveit::task_constructor::ContainerBase>
                         post_approach_sequence_ptr,  // Optionnal, e.g. gripper open
                     const moveit::core::JointModelGroup& jmg,
                     const std::string& stage_name,                                            //
                     const std::string& from_object_name,                                      //
                     const std::string& to_object_name,                                        //
                     const std::string& group_name,                                            //
                     const std::string& eef_name,                                              //
                     const std::string& approach_offset_link,                                  //
                     const Eigen::Isometry3d& approach_offset,                                 //
                     double angle_delta,                                                       //
                     double pre_approach_distance,                                             //
                     std::vector<std::pair<std::string, std::string>>& allow_collision_names,  //
                     const std::string& controller_name);

}  // namespace mtc

#endif  // APPROACH_RETREAT_H_
