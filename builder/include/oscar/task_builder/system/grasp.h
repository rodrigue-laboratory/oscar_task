#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <oscar/task_builder/system/controller_id.h>
#include <oscar/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

/// Position only control
/* void insertTipToPipette(moveit::task_constructor::ContainerBase& container, */
/*                         const JointPositionControllerID& joint_position_controller_id); */

class GraspObjectFromGripper
{
public:
  GraspObjectFromGripper(const std::string& planning_group,                              //
                         const std::string& planning_end_effector,                       //
                         const JointPositionControllerID& joint_position_controller_id,  //
                         const RobotiqGripper2f140ID& gripper_id,                        //
                         const RobotSetPayloadID& set_payload_id);                       //

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double approach,                                                //
                      double retreat,                                                 //
                      double grasp_speed,                                             //
                      double grasp_force_scaling,                                     //
                      double gap_offset = 0.02);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double approach,                                                //
                      double retreat,                                                 //
                      double grasp_speed,                                             //
                      double grasp_force_scaling,                                     //
                      double gap_offset = 0.02);

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const JointPositionControllerID joint_position_controller_id_;
  const RobotiqGripper2f140ID gripper_id_;
  const RobotSetPayloadID& set_payload_id_;
};

class UngraspObjectFromGripper
{
public:
  UngraspObjectFromGripper(const std::string& planning_group,                                   //
                           const std::string& planning_end_effector,                            //
                           const std::string& robot_base_link,                                  //
                           const std::string& robot_eef_link,                                   //
                           const std::string& cartesian_force_controller_name,                  //
                           const JointPositionControllerID& joint_position_controller_id,       //
                           const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                           const RobotiqSensorFT300ID& ft_sensor_id,                            //
                           const RobotiqGripper2f140ID& gripper_id,                             //
                           const CartesianFeedbackID& cartesian_feedback_id,                    //
                           const MoveToSolutionID& move_to_solution_id,                         //
                           const RobotSetPayloadID& set_payload_id);                            //

  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach_distance,                                   //
                      double insert_distance,                                         //
                      double pre_retreat_distance,                                    //
                      double retreat_distance,                                        //
                      double target_force,                                            //
                      double error_scaling,                                           //
                      double gap_size = 0.14,                                         //
                      double ungrasp_speed = 0.03);                                   //

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach_distance,                                   //
                      double insert_distance,                                         //
                      double pre_retreat_distance,                                    //
                      double retreat_distance,                                        //
                      double gap_size = 0.14,                                         //
                      double ungrasp_speed = 0.03);                                   //

private:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const std::string robot_base_link_;
  const std::string robot_eef_link_;
  const std::string cartesian_force_controller_name_;
  const JointPositionControllerID joint_position_controller_id_;
  const FZICartesianForceControllerID cartesian_force_controller_id_;
  const RobotiqSensorFT300ID ft_sensor_id_;
  const RobotiqGripper2f140ID gripper_id_;
  const CartesianFeedbackID cartesian_feedback_id_;
  const MoveToSolutionID move_to_solution_id_;
  const RobotSetPayloadID& set_payload_id_;

  const fzi_cartesian_controllers::StateFeedbackTopics controller_feedback_topics_;
};

}  // namespace task_builder
}  // namespace oscar
