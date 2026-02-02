#pragma once

#include <oscar/task_builder/definitions.h>
#include <oscar/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

namespace oscar {
namespace task_builder {

/**
 * @brief MTC building blocks for grasping an object
 *
 * TODO add schematic of task
 *
 * @param container              The task construction which will be inserted into.
 * @param monitoring_stage_ptr   Hook into successful initial-phase solutions.
 * @param solver                 Planner interface used for the task.
 * @param stage_name             Name given to the container task.
 * @param group_name             Name of planning group.
 * @param eef_name
 * @param ik_frame               Frame to move wrt. the `object_offset` (Robot link or attached collision object/subframe).
 * @param object                 Collision object/subframe.
 * @param object_offset          Pose offset wrt. `to_object`.
 * @param angle_delta            Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param approach_min_distance  Minimum distance to move.
 * @param approach_max_distance  Maximum distance to move.
 * @param retreat_min_distance   Minimum distance to move.
 * @param retreat_max_distance   Maximum distance to move.
 * @param allow_collision_names  Allow/Disallow collisions pair sequence
 * @param attached_object_names  Attach/Detach object pair sequence, second object MUST be a link or attached object
 * @param grasp_object_ptr       Optional container inserted before the move to retreat stage.
 * @param approach_wrapper       Callback for adding/modyfing this stage properties.
 * @param retreat_wrapper        Callback for adding/modyfing this stage properties.
 */
void graspObject(moveit::task_constructor::ContainerBase& container,                     //
                 moveit::task_constructor::Stage* monitoring_stage_ptr,                  //
                 moveit::task_constructor::solvers::PlannerInterfacePtr solver,          //
                 const std::string& stage_name,                                          //
                 const std::string& group_name,                                          //
                 const std::string& eef_name,                                            //
                 const std::string& ik_frame,                                            //
                 const Eigen::Isometry3d& ik_frame_offset,                               //
                 const std::string& object,                                              //
                 const Eigen::Isometry3d& object_offset,                                 //
                 double angle_delta,                                                     //
                 double approach_min_distance,                                           //
                 double approach_max_distance,                                           //
                 double retreat_min_distance,                                            //
                 double retreat_max_distance,                                            //
                 NamePairs& allow_collision_names,                                       //
                 NamePairs& attached_object_names,                                       //
                 moveit::task_constructor::Stage::pointer&& grasp_object_ptr = nullptr,  //
                 StageWrapper::pointer&& approach_wrapper = nullptr,                     //
                 StageWrapper::pointer&& retreat_wrapper = nullptr);                     //

void graspObject(moveit::task_constructor::ContainerBase& container,             //
                 moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                 const std::string& stage_name,                                  //
                 const std::string& group_name,                                  //
                 const std::string& eef_name,                                    //
                 const std::string& ik_frame,                                    //
                 const Eigen::Isometry3d& ik_frame_offset,                       //
                 const std::string& object,                                      //
                 const Eigen::Isometry3d& object_offset,                         //
                 double approach_distance,                                       //
                 double retreat_distance,                                        //
                 NamePairs& allow_collision_names,                               //
                 NamePairs& attached_object_names,                               //
                 moveit::task_constructor::Stage::pointer&& grasp_object_ptr,    //
                 StageWrapper::pointer&& move_to_wrapper,                        //
                 StageWrapper::pointer&& approach_wrapper,                       //
                 StageWrapper::pointer&& retreat_wrapper);                       //

}  // namespace task_builder
}  // namespace oscar
