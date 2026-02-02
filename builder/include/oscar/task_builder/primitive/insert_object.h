#pragma once

#include <oscar/task_builder/definitions.h>
#include <oscar/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

namespace oscar {
namespace task_builder {

void insertAttachObject(moveit::task_constructor::ContainerBase& container,                  //
                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                        const std::string& stage_name,                                       //
                        const std::string& group_name,                                       //
                        const std::string& eef_name,                                         //
                        const std::string& from_object,                                      //
                        const Eigen::Isometry3d& from_object_offset,                         //
                        const std::string& to_object,                                        //
                        const Eigen::Isometry3d& to_object_offset,                           //
                        double pre_approach_distance,                                        //
                        double approach_distance,                                            //
                        double pre_retreat_distance,                                         //
                        double retreat_distance,                                             //
                        NamePairs& allow_collision_names,                                    //
                        NamePairs& disallow_collision_names,                                 //
                        NamePairs& attached_object_names,                                    //
                        moveit::task_constructor::Stage::pointer&& insert_object_stage_ptr,  //
                        StageWrapper::pointer&& move_to_wrapper,                             //
                        StageWrapper::pointer&& pre_approach_wrapper,                        //
                        StageWrapper::pointer&& approach_wrapper,                            //
                        StageWrapper::pointer&& pre_retreat_wrapper,                         //
                        StageWrapper::pointer&& retreat_wrapper);                            //

/**
 * @brief Fill the MTC container with the Approach Retreat stage/container sequence/s
 *
 * TODO add schematic of task
 *
 * @param container                  The task construction which will be inserted into.
 * @param monitoring_stage_ptr       Hook into successful initial-phase solutions.
 * @param solver                     Planner interface used for the task.
 * @param stage_name                 Name given to the container task.
 * @param group_name                 Name of planning group.
 * @param eef_name
 * @param from_object                Robot link, attached collision object/subframe.
 * @param to_object                  Robot link, collision object/subframe.
 * @param object_offset              Pose offset wrt. `to_object`.
 * @param angle_delta                Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param pre_approach_min_distance  Minimum distance to move.
 * @param pre_approach_max_distance  Maximum distance to move.
 * @param approach_distance          Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param pre_retreat_distance       Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param retreat_min_distance       Minimum distance to move.
 * @param retreat_max_distance       Maximum distance to move.
 * @param allow_collision_names      Allow collisions pair sequence
 * @param attached_object_names      Attach object pair sequence, second object MUST be a link or attached object
 * @param insert_object_stage_ptr    Optional container inserted before the move to pre-retreat stage.
 * @param pre_approach_wrapper       Callback for adding/modyfing this stage properties.
 * @param approach_wrapper           Callback for adding/modyfing this stage properties.
 * @param pre_retreat_wrapper        Callback for adding/modyfing this stage properties.
 * @param retreat_wrapper            Callback for adding/modyfing this stage properties.
 */
void insertAttachObject(moveit::task_constructor::ContainerBase& container,                            //
                        moveit::task_constructor::Stage* monitoring_stage_ptr,                         //
                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,                 //
                        const std::string& stage_name,                                                 //
                        const std::string& group_name,                                                 //
                        const std::string& eef_name,                                                   //
                        const std::string& from_object,                                                //
                        const Eigen::Isometry3d& from_object_offset,                                   //
                        const std::string& to_object,                                                  //
                        const Eigen::Isometry3d& to_object_offset,                                     //
                        double angle_delta,                                                            //
                        double pre_approach_min_distance,                                              //
                        double pre_approach_max_distance,                                              //
                        double approach_distance,                                                      //
                        double pre_retreat_distance,                                                   //
                        double retreat_min_distance,                                                   //
                        double retreat_max_distance,                                                   //
                        NamePairs& allow_collision_names,                                              //
                        NamePairs& disallow_collision_names,                                           //
                        NamePairs& attached_object_names,                                              //
                        moveit::task_constructor::Stage::pointer&& insert_object_stage_ptr = nullptr,  //
                        StageWrapper::pointer&& pre_approach_wrapper = nullptr,                        //
                        StageWrapper::pointer&& approach_wrapper = nullptr,                            //
                        StageWrapper::pointer&& pre_retreat_wrapper = nullptr,                         //
                        StageWrapper::pointer&& retreat_wrapper = nullptr);                            //

/**
 * @brief Fill the MTC container with the Approach Retreat stage/container sequence/s
 *
 * TODO add schematic of task
 *
 * @param container                  The task construction which will be inserted into.
 * @param monitoring_stage_ptr       Hook into successful initial-phase solutions.
 * @param solver                     Planner interface used for the task.
 * @param stage_name                 Name given to the container task.
 * @param group_name                 Name of planning group.
 * @param eef_name
 * @param from_object                Robot link, attached collision object/subframe.
 * @param to_object                  Robot link, collision object/subframe.
 * @param object_offset              Pose offset wrt. `to_object`.
 * @param angle_delta                Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param pre_approach_min_distance  Minimum distance to move.
 * @param pre_approach_max_distance  Maximum distance to move.
 * @param approach_distance          Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param pre_retreat_distance       Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param retreat_min_distance       Minimum distance to move.
 * @param retreat_max_distance       Maximum distance to move.
 * @param disallow_collision_names   Disallow collisions pair sequence after releasing the object
 * @param detached_object_names      Detach object pair sequence, second object MUST be a link or attached object
 * @param release_object_stage_ptr   Optional container inserted before the move to pre-retreat stage.
 * @param pre_approach_wrapper       Callback for adding/modyfing this stage properties.
 * @param approach_wrapper           Callback for adding/modyfing this stage properties.
 * @param pre_retreat_wrapper        Callback for adding/modyfing this stage properties.
 * @param retreat_wrapper            Callback for adding/modyfing this stage properties.
 */
void insertReleaseObject(moveit::task_constructor::ContainerBase& container,                             //
                         moveit::task_constructor::Stage* monitoring_stage_ptr,                          //
                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,                  //
                         const std::string& stage_name,                                                  //
                         const std::string& group_name,                                                  //
                         const std::string& eef_name,                                                    //
                         const std::string& from_object,                                                 //
                         const Eigen::Isometry3d& from_object_offset,                                    //
                         const std::string& to_object,                                                   //
                         const Eigen::Isometry3d& to_object_offset,                                      //
                         double angle_delta,                                                             //
                         double pre_approach_min_distance,                                               //
                         double pre_approach_max_distance,                                               //
                         double approach_distance,                                                       //
                         double pre_retreat_distance,                                                    //
                         double retreat_min_distance,                                                    //
                         double retreat_max_distance,                                                    //
                         NamePairs& allow_collision_names,                                               //
                         NamePairs& diallow_collision_names,                                             //
                         NamePairs& detached_object_names,                                               //
                         moveit::task_constructor::Stage::pointer&& release_object_stage_ptr = nullptr,  //
                         StageWrapper::pointer&& pre_approach_wrapper = nullptr,                         //
                         StageWrapper::pointer&& approach_wrapper = nullptr,                             //
                         StageWrapper::pointer&& pre_retreat_wrapper = nullptr,                          //
                         StageWrapper::pointer&& retreat_wrapper = nullptr);                             //

void insertReleaseObject(moveit::task_constructor::ContainerBase& container,                             //
                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,                  //
                         const std::string& stage_name,                                                  //
                         const std::string& group_name,                                                  //
                         const std::string& eef_name,                                                    //
                         const std::string& ik_frame,                                                    //
                         const std::string& from_object,                                                 //
                         const Eigen::Isometry3d& from_object_offset,                                    //
                         const std::string& to_object,                                                   //
                         const Eigen::Isometry3d& to_object_offset,                                      //
                         double pre_approach_distance,                                                   //
                         double approach_distance,                                                       //
                         double pre_retreat_distance,                                                    //
                         double retreat_distance,                                                        //
                         NamePairs& approach_allow_collision_names,                                      //
                         NamePairs& detach_object_names,                                                 //
                         NamePairs& retreat_disallow_collision_names,                                    //
                         moveit::task_constructor::Stage::pointer&& release_object_stage_ptr = nullptr,  //
                         StageWrapper::pointer&& move_to = nullptr,                                      //
                         StageWrapper::pointer&& pre_approach_wrapper = nullptr,                         //
                         StageWrapper::pointer&& approach_wrapper = nullptr,                             //
                         StageWrapper::pointer&& pre_retreat_wrapper = nullptr,                          //
                         StageWrapper::pointer&& retreat_wrapper = nullptr);                             //

}  // namespace task_builder
}  // namespace oscar
