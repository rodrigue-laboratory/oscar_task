#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <mimik/task_builder/system/controller_id.h>
#include <mimik/task_builder/system/utilities.h>
#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

class AspirateDispenseBase
{
public:
  AspirateDispenseBase(const std::string& planning_group,                                   //
                       const std::string& planning_end_effector,                            //
                       const std::string& robot_base_link,                                  //
                       const std::string& robot_eef_link,                                   //
                       const std::string& cartesian_force_controller_name,                  //
                       const JointPositionControllerID& joint_position_controller_id,       //
                       const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                       const RobotiqSensorFT300ID& ft_sensor_id,                            //
                       const MimikPipetteP200ControllerID& pipette_id,                      //
                       const CartesianFeedbackID& cartesian_feedback_id,                    //
                       const MoveToSolutionID& move_to_solution_id);

protected:
  void setupNoContact(moveit::task_constructor::ContainerBase& container,                //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,             //
                      moveit::task_constructor::Stage::pointer&& pipette_command_stage,  //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,     //
                      const std::string& from,                                           //
                      const Eigen::Isometry3d& from_offset,                              //
                      const std::string& to,                                             //
                      const Eigen::Isometry3d& to_offset,                                //
                      double pre_approach,                                               //
                      double approach,                                                   //
                      double pre_retreat,                                                //
                      double retreat);                                                   //

  /* apply wrench to the bottom, then move up by an offset. Avoids unwanted vaccum */
  void setupInContact(moveit::task_constructor::ContainerBase& container,                //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,             //
                      moveit::task_constructor::Stage::pointer&& pipette_command_stage,  //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,     //
                      const std::string& from,                                           //
                      const Eigen::Isometry3d& from_offset,                              //
                      const std::string& to,                                             //
                      const Eigen::Isometry3d& to_offset,                                //
                      double pre_approach,                                               //
                      double approach,                                                   //
                      double pre_retreat,                                                //
                      double retreat,                                                    //
                      ApproachContactForce contact);                                     //
  /* aspirate to the bottom while applying a constant force */
  void setupInContactv2(moveit::task_constructor::ContainerBase& container,                //
                        moveit::task_constructor::Stage* monitoring_stage_ptr,             //
                        moveit::task_constructor::Stage::pointer&& pipette_command_stage,  //
                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,     //
                        const std::string& from,                                           //
                        const Eigen::Isometry3d& from_offset,                              //
                        const std::string& to,                                             //
                        const Eigen::Isometry3d& to_offset,                                //
                        double pre_approach,                                               //
                        double approach,                                                   //
                        double pre_retreat,                                                //
                        double retreat,                                                    //
                        ApproachContactForce contact);                                     //

protected:
  const std::string planning_group_;
  const std::string planning_end_effector_;
  const std::string robot_base_link_;
  const std::string robot_eef_link_;
  const std::string cartesian_force_controller_name_;
  const JointPositionControllerID joint_position_controller_id_;
  const FZICartesianForceControllerID cartesian_force_controller_id_;
  const RobotiqSensorFT300ID ft_sensor_id_;
  const MimikPipetteP200ControllerID pipette_id_;
  const CartesianFeedbackID cartesian_feedback_id_;
  const MoveToSolutionID move_to_solution_id_;

  const fzi_cartesian_controllers::StateFeedbackTopics controller_feedback_topics_;
};

class AspirateLiquid : public AspirateDispenseBase
{
public:
  AspirateLiquid(const std::string& planning_group,                                   //
                 const std::string& planning_end_effector,                            //
                 const std::string& robot_base_link,                                  //
                 const std::string& robot_eef_link,                                   //
                 const std::string& cartesian_force_controller_name,                  //
                 const JointPositionControllerID& joint_position_controller_id,       //
                 const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                 const RobotiqSensorFT300ID& ft_sensor_id,                            //
                 const MimikPipetteP200ControllerID& pipette_id,                      //
                 const CartesianFeedbackID& cartesian_feedback_id,                    //
                 const MoveToSolutionID& move_to_solution_id);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      double distance_below_liquid,                                   //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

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
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double min_distance_above_bottom,                               //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      double distance_below_liquid,                                   //
                      double min_distance_above_bottom,                               //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double distance_below_liquid,                                   //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double distance_below_liquid,                                   //
                      double min_distance_above_bottom,                               //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      std::size_t back_and_forth = 0);
};

class DispenseLiquid : public AspirateDispenseBase
{
public:
  DispenseLiquid(const std::string& planning_group,                                   //
                 const std::string& planning_end_effector,                            //
                 const std::string& robot_base_link,                                  //
                 const std::string& robot_eef_link,                                   //
                 const std::string& cartesian_force_controller_name,                  //
                 const JointPositionControllerID& joint_position_controller_id,       //
                 const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                 const RobotiqSensorFT300ID& ft_sensor_id,                            //
                 const MimikPipetteP200ControllerID& pipette_id,                      //
                 const CartesianFeedbackID& cartesian_feedback_id,                    //
                 const MoveToSolutionID& move_to_solution_id);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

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
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      double distance_below_liquid,                                   //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double min_distance_above_bottom,                               //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      double distance_below_liquid,                                   //
                      double min_distance_above_bottom,                               //
                      double pre_approach,                                            //
                      double approach,                                                //
                      double pre_retreat,                                             //
                      double retreat,                                                 //
                      ApproachContactForce contact,                                   //
                      double volume,                                                  //
                      double speed,                                                   //
                      double mix_volume = 0,                                          //
                      double mix_speed = 0,                                           //
                      std::size_t mix_back_and_forth = 0,                             //
                      bool dispense_all = true);

  void setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double distance_below_liquid,
                      double pre_approach,                 //
                      double approach,                     //
                      double pre_retreat,                  //
                      double retreat,                      //
                      double volume,                       //
                      double speed,                        //
                      double mix_volume = 0,               //
                      double mix_speed = 0,                //
                      std::size_t mix_back_and_forth = 0,  //
                      bool dispense_all = true);

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& object_map,                                    //
                      const std::string& from,                                        //
                      const Eigen::Isometry3d& from_offset,                           //
                      const std::string& to,                                          //
                      const Eigen::Isometry3d& to_offset,                             //
                      double distance_below_liquid,
                      double min_distance_above_bottom,    //
                      double pre_approach,                 //
                      double approach,                     //
                      double pre_retreat,                  //
                      double retreat,                      //
                      ApproachContactForce contact,        //
                      double volume,                       //
                      double speed,                        //
                      double mix_volume = 0,               //
                      double mix_speed = 0,                //
                      std::size_t mix_back_and_forth = 0,  //
                      bool dispense_all = true);
};

}  // namespace task_builder
}  // namespace mimik
