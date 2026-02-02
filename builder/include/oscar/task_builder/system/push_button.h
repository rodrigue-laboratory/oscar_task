#pragma once

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <oscar/task_builder/system/controller_id.h>

#include <sodf/object.h>
#include <sodf/behavior/state.h>

namespace oscar {
namespace task_builder {

class PushButtonFromStylus
{
public:
  PushButtonFromStylus(const std::string& planning_group,         //
                       const std::string& planning_end_effector,  //
                       const JointPositionControllerID& joint_position_controller_id);

  void pushButton(moveit::task_constructor::ContainerBase& container,             //
                  moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                  sodf::ObjectMap& object_map,                                    //
                  const std::string& from,                                        //
                  const std::string& to,                                          //
                  const Eigen::Isometry3d& to_offset, double approach, double retreat);

  void pushTouchscreenButtonSequence(moveit::task_constructor::ContainerBase& container,             //
                                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                     sodf::ObjectMap& object_map,                                    //
                                     const std::string& from,                                        //
                                     const std::string& to,                                          //
                                     const Eigen::Isometry3d& to_offset,                             //
                                     const std::string& end_state,                                   //
                                     const std::vector<std::string>& end_actions,                    //
                                     double approach,                                                //
                                     double retreat);

  void pushTouchscreenButtonSequence(moveit::task_constructor::ContainerBase& container,             //
                                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                     sodf::ObjectMap& object_map,                                    //
                                     const std::string& from,                                        //
                                     const Eigen::Isometry3d& from_offset,                           //
                                     const std::string& to,                                          //
                                     const Eigen::Isometry3d& to_offset,                             //
                                     const std::string& end_state,                                   //
                                     const std::vector<std::string>& end_actions,                    //
                                     double approach,                                                //
                                     double retreat);

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const JointPositionControllerID joint_position_controller_id_;
};

}  // namespace task_builder
}  // namespace oscar
