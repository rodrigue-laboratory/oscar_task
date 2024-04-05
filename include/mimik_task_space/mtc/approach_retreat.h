#ifndef APPROACH_RETREAT_H_
#define APPROACH_RETREAT_H_

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

#include <mimik_task_space/mtc/utils.h>

namespace mtc {

/**
 * @brief Approach object
 *
 * TODO add schematic of task
 *
 * @param container                  The task construction which will be inserted into.
 * @param monitoring_stage_ptr       Hook into successful initial-phase solutions.
 * @param solver                     Planner interface used for the task.
 * @param group_name                 Name of planning group.
 * @param eef_name
 * @param from_object                Robot link, attached collision object/subframe.
 * @param to_object                  Robot link, collision object/subframe.
 * @param object_offset              Pose offset wrt. `to_object`.
 * @param angle_delta                Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param approach_min_distance      Minimum distance to move.
 * @param approach_max_distance      Maximum distance to move.
 * @param approach_stage_cb          Callback for modyfing this stage.
 */
void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::Stage* monitoring_stage_ptr,          //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& object_offset,                         //
              double angle_delta,                                             //
              double approach_min_distance,                                   //
              double approach_max_distance,                                   //
              CallbackGenerator::pointer&& approach_stage_cb = nullptr);      //

/**
 * @brief Approach
 *
 * TODO add schematic of task
 *
 * @param container                 The task construction which will be inserted into.
 * @param monitoring_stage_ptr      Hook into successful initial-phase solutions.
 * @param solver                    Planner interface used for the task.
 * @param stage_name                Name given to the container task.
 * @param group_name                Name of planning group.
 * @param eef_name
 * @param from_object               Robot link, attached collision object/subframe.
 * @param to_object                 Robot link, collision object/subframe.
 * @param object_offset             Pose offset wrt. `to_object`.
 * @param angle_delta               Angular steps (rad) wrt. `object_offset` in the X axis.
 * @param pre_approach_min_distance Minimum distance to move.
 * @param pre_approach_max_distance Maximum distance to move.
 * @param approach_distance         Offset distance wrt. `object_offset`. Upwards the X axis.
 * @param pre_approach_stage_cb     Callback for modyfing this stage.
 * @param approach_stage_cb         Callback for modyfing this stage.
 */
void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::Stage* monitoring_stage_ptr,          //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& object_offset,                         //
              double angle_delta,                                             //
              double pre_approach_min_distance,                               //
              double pre_approach_max_distance,                               //
              double approach_distance,                                       //
              CallbackGenerator::pointer&& pre_approach_stage_cb = nullptr,   //
              CallbackGenerator::pointer&& approach_stage_cb = nullptr);      //

/**
 * @brief Fill the MTC container with the Retreat stage
 *
 * TODO add schematic of task
 *
 * @param container            The task construction which will be inserted into.
 * @param solver               Planner interface used for the task.
 * @param ik_frame             Robot link, attached collision object/subframe.
 * @param from_object          Robot link, attached collision object/subframe.
 * @param retreat_min_distance Minimum distance to move.
 * @param retreat_max_distance Maximum distance to move.
 * @param retreat_stage_cb      Callback for adding/modyfing this stage properties.
 */
void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             CallbackGenerator::pointer&& retreat_stage_cb = nullptr);       //

/**
 * @brief Fill the MTC container with the Retreat/Pre-Retreat stage
 *
 * TODO add schematic of task
 *
 * @param container            The task construction which will be inserted into.
 * @param solver               Planner interface used for the task.
 * @param ik_frame             Robot link, attached collision object/subframe.
 * @param from_object          Robot link, attached collision object/subframe.
 * @param pre_retreat_distance Pre retreat distance to move.
 * @param retreat_min_distance Minimum distance to move.
 * @param retreat_max_distance Maximum distance to move.
 * @param pre_retreat_stage_cb Callback for adding/modyfing this stage properties.
 * @param retreat_stage_cb     Callback for adding/modyfing this stage properties.
 */
void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double pre_retreat_distance,                                    //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             CallbackGenerator::pointer&& pre_retreat_stage_cb,              //
             CallbackGenerator::pointer&& retreat_stage_cb);                 //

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
 * @param pre_approach_container_ptr Optional container inserted before the move to approach stage.
 * @param pre_retreat_container_ptr  Optional container inserted before the move to retreat stage.
 * @param pre_approach_stage_cb      Callback for adding/modyfing this stage properties.
 * @param approach_stage_cb          Callback for adding/modyfing this stage properties.
 * @param pre_retreat_stage_cb       Callback for adding/modyfing this stage properties.
 * @param retreat_stage_cb           Callback for adding/modyfing this stage properties.
 */

void approachRetreat(moveit::task_constructor::ContainerBase& container,                     //
                     moveit::task_constructor::Stage* monitoring_stage_ptr,                  //
                     moveit::task_constructor::Stage::pointer&& pre_approach_container_ptr,  //
                     moveit::task_constructor::Stage::pointer&& pre_retreat_container_ptr,   //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,          //
                     const std::string& stage_name,                                          //
                     const std::string& group_name,                                          //
                     const std::string& eef_name,                                            //
                     const std::string& from_object,                                         //
                     const std::string& to_object,                                           //
                     const Eigen::Isometry3d& object_offset,                                 //
                     double angle_delta,                                                     //
                     double pre_approach_min_distance,                                       //
                     double pre_approach_max_distance,                                       //
                     double approach_distance,                                               //
                     double pre_retreat_distance,                                            //
                     double retreat_min_distance,                                            //
                     double retreat_max_distance,                                            //
                     moveit::task_constructor::Stage::pointer&& pre_retreat_stage_ptr,       //
                     CallbackGenerator::pointer&& pre_approach_stage_cb = nullptr,           //
                     CallbackGenerator::pointer&& approach_stage_cb = nullptr,               //
                     CallbackGenerator::pointer&& pre_retreat_stage_cb = nullptr,            //
                     CallbackGenerator::pointer&& retreat_stage_cb = nullptr);               //

}  // namespace mtc

#endif  // APPROACH_RETREAT_H_
