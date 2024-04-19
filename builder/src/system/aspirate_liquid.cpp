#include <mimik/task_builder/system/aspirate_liquid.h>

#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/definitions.h>

#include <mimik/task_builder/primitive/approach_retreat.h>
#include <mimik/task_builder/robot/move_to_solution.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/system/apply_wrench.h>

namespace mimik {
namespace task_builder {

namespace {
void liquidSetupNonContact(moveit::task_constructor::ContainerBase& container,              //
                           moveit::task_constructor::Stage* monitoring_stage_ptr,           //
                           moveit::task_constructor::Stage::pointer&& post_approach_stage,  //
                           moveit::task_constructor::solvers::PlannerInterfacePtr solver,   //
                           const std::string& group_name,                                   //
                           const std::string& eef_name,                                     //
                           const std::string& from,                                         //
                           const std::string& to,                                           //
                           const Eigen::Isometry3d& object_offset,                          //
                           double angle_delta,                                              //
                           double pre_approach_min_distance,                                //
                           double pre_approach_max_distance,                                //
                           double approach_distance,                                        //
                           double pre_retreat_distance,                                     //
                           double retreat_min_distance,                                     //
                           double retreat_max_distance,                                     //
                           double volume, double speed, std::size_t back_and_forth,
                           const JointPositionControllerID& joint_position_controller_id,
                           const MimikPipetteP200ControllerID& pipette_id)
{
  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  // Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  // Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  approachRetreat(container,                        //
                  monitoring_stage_ptr,             //
                  solver,                           //
                  "aspirate_liquid_sequence",       //
                  group_name,                       //
                  eef_name,                         //
                  from,                             //
                  to,                               //
                  object_offset,                    //
                  angle_delta,                      //
                  pre_approach_min_distance,        //
                  pre_approach_max_distance,        //
                  approach_distance,                //
                  pre_retreat_distance,             //
                  retreat_min_distance,             //
                  retreat_max_distance,             //
                  std::move(post_approach_stage),   //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //
}

void liquidSetupInContact(moveit::task_constructor::ContainerBase& container,              //
                          moveit::task_constructor::Stage* monitoring_stage_ptr,           //
                          moveit::task_constructor::Stage::pointer&& post_approach_stage,  //
                                                                                           //
                          moveit::task_constructor::solvers::PlannerInterfacePtr solver,   //
                          const std::string& group_name,                                   //
                          const std::string& eef_name,                                     //
                          const std::string& from,                                         //
                          const std::string& to,                                           //
                          const Eigen::Isometry3d& object_offset,                          //
                          double angle_delta,                                              //
                          double pre_approach_min_distance,                                //
                          double pre_approach_max_distance,                                //
                          double approach_distance,                                        //
                          double pre_retreat_distance,                                     //
                          double retreat_min_distance,                                     //
                          double retreat_max_distance,                                     //
                          double volume, double speed, std::size_t back_and_forth,
                          const std::string& cartesian_force_controller_name,  //
                          const std::string& robot_base_link,                  //
                          const std::string& robot_eef_link,                   //
                          const fzi_cartesian_controllers::StateFeedbackTopics& controller_feedback_topics,
                          const JointPositionControllerID& joint_position_controller_id,       //
                          const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                          const RobotiqSensorFT300ID& ft_sensor_id,                            //
                          const MimikPipetteP200ControllerID& pipette_id,                      //
                          const CartesianFeedbackID& cartesian_feedback_id,                    //
                          const MoveToSolutionID& move_to_solution_id, bool inverse_target_wrench)

{
  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  /// Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* approach_wrapper_ptr = approach_wrapper.get();

    auto parameters = ApplyWrenchParameters(ft_sensor_id.send_command,                  //
                                            cartesian_feedback_id.start,                //
                                            cartesian_force_controller_id.start,        //
                                            cartesian_force_controller_id.send_wrench,  //
                                            cartesian_feedback_id.send_goal,            //
                                            cartesian_force_controller_name,            //
                                            from,                                       // offset_to_base
                                            robot_base_link,                            // base_link
                                            robot_eef_link,                             // eef_link
                                            from);                                      // eef_offset

    // Controller Config
    parameters.controller_config.error_scale = 0.4;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.025;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    double target_wrench = 5;
    double wrench_feedback = 4.5;
    if (inverse_target_wrench)
    {
      target_wrench *= -1;
      wrench_feedback *= -1;
    }

    parameters.controller_target_wrench.wrench.force.x = target_wrench;

    // Wait until feedback is reached
    parameters.feedback_wrench_goal.topic_name = controller_feedback_topics.sensor_wrench;
    parameters.feedback_wrench_goal.check_force_x = true;
    parameters.feedback_wrench_goal.goal.wrench.force.x =
        wrench_feedback;  // Must be a little lower then the traget wrench

    applyWrench(approach_wrapper_ptr, parameters);

    // stop only the feedback
    stopWrench(approach_wrapper_ptr,  //
               "",                    // CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP
               "",                    // CTRL_ID_ROBOT_SEND_WRENCH
               cartesian_feedback_id.stop);
  }

  /// Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* pre_retreat_wrapper_ptr = pre_retreat_wrapper.get();

    auto parameters = ApplyWrenchParameters("",  // CTRL_ID_FTS
                                            cartesian_feedback_id.start,
                                            "",  // CTRL_ID_ROBOT_CARTESIAN_FORCE_START
                                            cartesian_force_controller_id.send_wrench, cartesian_feedback_id.send_goal,
                                            cartesian_force_controller_name, to, robot_base_link, from, to);

    // Controller Config
    parameters.controller_config.error_scale = 0.4;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.025;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    double target_wrench = -5;
    double feedback_pose = -pre_retreat_distance;
    if (inverse_target_wrench)
    {
      target_wrench *= -1;
      feedback_pose *= -1;
    }

    parameters.controller_target_wrench.wrench.force.x = target_wrench;

    // Wait until feedback is reached
    parameters.feedback_relative_pose_goal.topic_name = controller_feedback_topics.pose;
    parameters.feedback_relative_pose_goal.check_position_x = true;
    parameters.feedback_relative_pose_goal.goal.pose.position.x = feedback_pose;

    applyWrench(pre_retreat_wrapper_ptr, parameters);

    /// Send target wrench
    {
      geometry_msgs::WrenchStamped target_wrench;
      target_wrench.header.stamp = ros::Time::now();

      target_wrench.wrench.force.x = 0.0;
      target_wrench.wrench.force.y = 0.0;
      target_wrench.wrench.force.z = 0.0;

      target_wrench.wrench.torque.x = 0.0;
      target_wrench.wrench.torque.y = 0.0;
      target_wrench.wrench.torque.z = 0.0;

      auto stage = fzi_cartesian_controllers::sendWrench("Reset target wrench",
                                                         cartesian_force_controller_id.send_wrench, target_wrench);

      pre_retreat_wrapper->insertStageBefore(std::move(stage));
    }

    stopWrench(pre_retreat_wrapper_ptr, cartesian_force_controller_id.stop, cartesian_force_controller_id.send_wrench,
               cartesian_feedback_id.stop);

    /// Post end-trajectory Move to Joint Constraint
    {
      double max_distance = 0.5;

      auto callback =
          move_to_solution::moveToEndTrajectory(move_to_solution_id.end_trajectory, group_name, max_distance);
      pre_retreat_wrapper->insertCallback(callback);
    }
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_controller_id.controller));
  }

  approachRetreat(container,                        //
                  monitoring_stage_ptr,             //
                  solver,                           //
                  "aspirate_liquid_sequence",       //
                  group_name,                       //
                  eef_name,                         //
                  from,                             //
                  to,                               //
                  object_offset,                    //
                  angle_delta,                      //
                  pre_approach_min_distance,        //
                  pre_approach_max_distance,        //
                  approach_distance,                //
                  pre_retreat_distance,             //
                  retreat_min_distance,             //
                  retreat_max_distance,             //
                  std::move(post_approach_stage),   //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //
}

}  // namespace

AspirateLiquid::AspirateLiquid(const std::string& planning_group,                                   //
                               const std::string& planning_end_effector,                            //
                               const std::string& robot_base_link,                                  //
                               const std::string& robot_eef_link,                                   //
                               const std::string& cartesian_force_controller_name,                  //
                               const JointPositionControllerID& joint_position_controller_id,       //
                               const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                               const RobotiqSensorFT300ID& ft_sensor_id,                            //
                               const MimikPipetteP200ControllerID& pipette_id,                      //
                               const CartesianFeedbackID& cartesian_feedback_id,                    //
                               const MoveToSolutionID& move_to_solution_id)

  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , robot_base_link_(robot_base_link)
  , robot_eef_link_(robot_eef_link)
  , cartesian_force_controller_name_(cartesian_force_controller_name)
  , joint_position_controller_id_(joint_position_controller_id)
  , cartesian_force_controller_id_(cartesian_force_controller_id)
  , ft_sensor_id_(ft_sensor_id)
  , pipette_id_(pipette_id)
  , cartesian_feedback_id_(cartesian_feedback_id)
  , move_to_solution_id_(move_to_solution_id)
  , controller_feedback_topics_(fzi_cartesian_controllers::fillStateFeedbackTopics(cartesian_force_controller_name_))
{
}

void AspirateLiquid::setupNonContact(moveit::task_constructor::ContainerBase& container,             //
                                     moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                     const std::string& from,                                        //
                                     const std::string& to,                                          //
                                     double to_offset, double volume, double speed, std::size_t back_and_forth)

{
  double angle_delta = 2 * M_PI / 8.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.1;
  double approach_distance = 0.005;
  double pre_retreat_distance = approach_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.1;

  auto object_offset = Eigen::Isometry3d::Identity();
  object_offset.translation().x() = to_offset;

  auto post_approach_stage =
      mimik::pipette_p200::aspirateVolume("aspirate_liquid", pipette_id_.send_command, volume, speed, back_and_forth);

  liquidSetupNonContact(container,             //
                        monitoring_stage_ptr,  //
                        std::move(post_approach_stage),
                        solver,                     //
                        planning_group_,            //
                        planning_end_effector_,     //
                        from,                       //
                        to,                         //
                        object_offset,              //
                        angle_delta,                //
                        pre_approach_min_distance,  //
                        pre_approach_max_distance,  //
                        approach_distance,          //
                        pre_retreat_distance,       //
                        retreat_min_distance,       //
                        retreat_max_distance,       //
                        volume, speed, back_and_forth, joint_position_controller_id_, pipette_id_);
}

void AspirateLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
                                    moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                                    moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                    const std::string& from,                                        //
                                    const std::string& to,                                          //
                                    double to_offset,                                               //
                                    double volume, double speed, std::size_t back_and_forth)

{
  double angle_delta = 2 * M_PI / 8.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.1;
  double approach_distance = 0.005;
  double pre_retreat_distance = approach_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.1;

  auto object_offset = Eigen::Isometry3d::Identity();
  object_offset.translation().x() = to_offset;

  auto post_approach_stage =
      mimik::pipette_p200::aspirateVolume("aspirate_liquid", pipette_id_.send_command, volume, speed, back_and_forth);

  bool inverse_target_wrench = true;

  liquidSetupInContact(container,                       //
                       monitoring_stage_ptr,            //
                       std::move(post_approach_stage),  //
                       solver,                          //
                       planning_group_,                 //
                       planning_end_effector_,          //
                       from,                            //
                       to,                              //
                       object_offset,                   //
                       angle_delta,                     //
                       pre_approach_min_distance,       //
                       pre_approach_max_distance,       //
                       approach_distance,               //
                       pre_retreat_distance,            //
                       retreat_min_distance,            //
                       retreat_max_distance,            //
                       volume, speed, back_and_forth,
                       cartesian_force_controller_name_,  //
                       robot_base_link_,                  //
                       robot_eef_link_,                   //
                       controller_feedback_topics_,
                       joint_position_controller_id_,   //
                       cartesian_force_controller_id_,  //
                       ft_sensor_id_,                   //
                       pipette_id_,                     //
                       cartesian_feedback_id_,          //
                       move_to_solution_id_, inverse_target_wrench);
}

DispenseLiquid::DispenseLiquid(const std::string& planning_group,                                   //
                               const std::string& planning_end_effector,                            //
                               const std::string& robot_base_link,                                  //
                               const std::string& robot_eef_link,                                   //
                               const std::string& cartesian_force_controller_name,                  //
                               const JointPositionControllerID& joint_position_controller_id,       //
                               const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                               const RobotiqSensorFT300ID& ft_sensor_id,                            //
                               const MimikPipetteP200ControllerID& pipette_id,                      //
                               const CartesianFeedbackID& cartesian_feedback_id,                    //
                               const MoveToSolutionID& move_to_solution_id)

  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , robot_base_link_(robot_base_link)
  , robot_eef_link_(robot_eef_link)
  , cartesian_force_controller_name_(cartesian_force_controller_name)
  , joint_position_controller_id_(joint_position_controller_id)
  , cartesian_force_controller_id_(cartesian_force_controller_id)
  , ft_sensor_id_(ft_sensor_id)
  , pipette_id_(pipette_id)
  , cartesian_feedback_id_(cartesian_feedback_id)
  , move_to_solution_id_(move_to_solution_id)
  , controller_feedback_topics_(fzi_cartesian_controllers::fillStateFeedbackTopics(cartesian_force_controller_name_))
{
}

void DispenseLiquid::setupNonContact(moveit::task_constructor::ContainerBase& container,             //
                                     moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                     const std::string& from,                                        //
                                     const std::string& to,                                          //
                                     double to_offset, double volume, double speed, std::size_t back_and_forth)

{
  double angle_delta = 2 * M_PI / 8.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.1;
  double approach_distance = 0.005;
  double pre_retreat_distance = approach_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.1;

  auto object_offset = Eigen::Isometry3d::Identity();
  object_offset.translation().x() = -to_offset;

  auto post_approach_stage =
      mimik::pipette_p200::dispenseVolume("dispense_liquid", pipette_id_.send_command, volume, speed, back_and_forth);

  liquidSetupNonContact(container,                       //
                        monitoring_stage_ptr,            //
                        std::move(post_approach_stage),  //
                        solver,                          //
                        planning_group_,                 //
                        planning_end_effector_,          //
                        from,                            //
                        to,                              //
                        object_offset,                   //
                        angle_delta,                     //
                        pre_approach_min_distance,       //
                        pre_approach_max_distance,       //
                        approach_distance,               //
                        pre_retreat_distance,            //
                        retreat_min_distance,            //
                        retreat_max_distance,            //
                        volume, speed, back_and_forth, joint_position_controller_id_, pipette_id_);
}

void DispenseLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
                                    moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                                    moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                    const std::string& from,                                        //
                                    const std::string& to,                                          //
                                    double to_offset,                                               //
                                    double volume, double speed, std::size_t back_and_forth)

{
  double angle_delta = 2 * M_PI / 8.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.1;
  double approach_distance = 0.005;
  double pre_retreat_distance = approach_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.1;

  auto object_offset = Eigen::Isometry3d::Identity();
  object_offset.translation().x() = -to_offset;

  auto post_approach_stage =
      mimik::pipette_p200::dispenseVolume("dispense_liquid", pipette_id_.send_command, volume, speed, back_and_forth);

  bool inverse_target_wrench = false;

  liquidSetupInContact(container,                       //
                       monitoring_stage_ptr,            //
                       std::move(post_approach_stage),  //
                       solver,                          //
                       planning_group_,                 //
                       planning_end_effector_,          //
                       from,                            //
                       to,                              //
                       object_offset,                   //
                       angle_delta,                     //
                       pre_approach_min_distance,       //
                       pre_approach_max_distance,       //
                       approach_distance,               //
                       pre_retreat_distance,            //
                       retreat_min_distance,            //
                       retreat_max_distance,            //
                       volume, speed, back_and_forth,
                       cartesian_force_controller_name_,  //
                       robot_base_link_,                  //
                       robot_eef_link_,                   //
                       controller_feedback_topics_,
                       joint_position_controller_id_,   //
                       cartesian_force_controller_id_,  //
                       ft_sensor_id_,                   //
                       pipette_id_,                     //
                       cartesian_feedback_id_,          //
                       move_to_solution_id_, inverse_target_wrench);
}

}  // namespace task_builder

}  // namespace mimik
