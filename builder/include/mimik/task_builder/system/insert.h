#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <mimik/task_builder/system/controller_id.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

/// Position only control
/* void insertTipToPipette(moveit::task_constructor::ContainerBase& container, */
/*                         const JointPositionControllerID& joint_position_controller_id); */

class InsertTipToPipette
{
public:
  InsertTipToPipette(const std::string& planning_group,                                   //
                     const std::string& planning_end_effector,                            //
                     const std::string& robot_base_link,                                  //
                     const robot_state::RobotState& start_state,                          //
                     const std::string& cartesian_force_controller_name,                  //
                     const JointPositionControllerID& joint_position_controller_id,       //
                     const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                     const RobotiqSensorFT300ID& ft_sensor_id,                            //
                     const CartesianFeedbackID& cartesian_feedback_id,                    //
                     const MoveToSolutionID& move_to_solution_id,                         //
                     const std::vector<std::string>& eef_touch_links);                 //


  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const std::string& to,                                          //
                      const std::string& to_parent = "");                             //

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const std::string& to,                                          //
                      const std::string& to_parent = "");                             //

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const std::string& to,                                          //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat);

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const std::string robot_base_link_;
  const robot_state::RobotState start_state_;
  const std::string cartesian_force_controller_name_;
  const JointPositionControllerID joint_position_controller_id_;
  const FZICartesianForceControllerID cartesian_force_controller_id_;
  const RobotiqSensorFT300ID ft_sensor_id_;
  const CartesianFeedbackID cartesian_feedback_id_;
  const MoveToSolutionID move_to_solution_id_;
  const std::vector<std::string> eef_touch_links_;


  const fzi_cartesian_controllers::StateFeedbackTopics controller_feedback_topics_;
};

class EjectTipToBin
{
public:
  EjectTipToBin(const std::string& planning_group,                              //
                const std::string& planning_end_effector,                       //
                const std::string& robot_eef_link,                              //
                const JointPositionControllerID& joint_position_controller_id,  //
                const MimikPipetteP200ControllerID& pipette_id);                //

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const std::string& to,  //                                         //
                      double pre_approach,    //
                      double approach,        //
                      double pre_retreat,     //
                      double retreat);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const std::string& to,                                          //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat);

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const std::string robot_eef_link_;
  const JointPositionControllerID joint_position_controller_id_;
  const MimikPipetteP200ControllerID pipette_id_;
};

}  // namespace task_builder
}  // namespace mimik
