#pragma once

#include <mimik/task_builder/stage_wrapper.h>

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

namespace mimik {
namespace task_builder {
void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& approach_wrapper);                      //

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper);                      //

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper);                      //

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper);                      //

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper);                      //

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const Eigen::Isometry3d& ik_frame_offset,                       //
             const std::string& from_object,                                 //
             const Eigen::Isometry3d& from_object_offset,                    //
             double pre_retreat_distance,                                    //
             double retreat_distance,                                        //
             StageWrapper::pointer&& pre_retreat_wrapper,                    //
             StageWrapper::pointer&& retreat_wrapper);                       //

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const Eigen::Isometry3d& ik_frame_offset,                       //
             const std::string& from_object,                                 //
             const Eigen::Isometry3d& from_object_offset,                    //
             double retreat_distance,                                        //
             StageWrapper::pointer&& retreat_wrapper);                       //

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double pre_retreat_distance,                                    //
             double retreat_distance,                                        //
             StageWrapper::pointer&& pre_retreat_wrapper,                    //
             StageWrapper::pointer&& retreat_wrapper);                       //

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const std::string& to_object,                                        //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper);                            //

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper);                            //

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper);                            //

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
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
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper);                            //

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double approach_distance,                                            //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& retreat_wrapper);                            //

}  // namespace task_builder
}  // namespace mimik
