#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <oscar/task_builder/system/controller_id.h>
#include <oscar/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

class SpreadFromPassiveCellSpreader
{
public:
  SpreadFromPassiveCellSpreader(const std::string& planning_group,         //
                                const std::string& planning_end_effector,  //
                                const JointPositionControllerID& joint_position_controller_id);

  void setup(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             sodf::ObjectMap& object_map,                                    //
             const std::string& from,                                        //
             const Eigen::Isometry3d& from_offset,                           //
             const std::string& to,                                          //
             const Eigen::Isometry3d& to_offset,                             //
             double pre_approach,                                            //
             double approach,                                                //
             double pre_retreat,                                             //
             double retreat,                                                 //
             moveit::task_constructor::Stage::pointer&& spread_stage_ptr = nullptr);

  void setupFromSubstance(moveit::task_constructor::ContainerBase& container,                    //
                          moveit::task_constructor::solvers::PlannerInterfacePtr solver,         //
                          moveit::task_constructor::solvers::PlannerInterfacePtr spread_solver,  //
                          sodf::ObjectMap& object_map,                                           //
                          const std::string& from,                                               //
                          const Eigen::Isometry3d& from_offset,                                  //
                          const std::string& to,                                                 //
                          const Eigen::Isometry3d& to_offset,                                    //
                          double pre_approach,                                                   //
                          double approach,                                                       //
                          double pre_retreat,                                                    //
                          double retreat);

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const JointPositionControllerID joint_position_controller_id_;
};

}  // namespace task_builder
}  // namespace oscar
