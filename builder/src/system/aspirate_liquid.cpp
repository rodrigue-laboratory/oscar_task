#include <mimik/task_builder/system/aspirate_liquid.h>

#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/definitions.h>
#include <mimik/task_builder/shared_to_unique.h>

#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/robot/move_to_solution.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/system/apply_wrench.h>

#include <mimik_task_msgs/MtcTask.h>

#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/move_relative.h>

#include <sodf/elements/container.h>

namespace mimik {
namespace task_builder {

sodf::elements::Container* computeOffsets(sodf::ObjectMap& object_map,              //
                                          const std::string_view& from_object_sv,   //
                                          const std::string_view& from_element_sv,  //
                                          const std::string_view& to_object_sv,     //
                                          const std::string_view& to_element_sv,    //
                                          Eigen::Isometry3d& from_offset,           //
                                          Eigen::Isometry3d& to_offset)
{
  // find objects
  auto from_object = object_map.find(from_object_sv);
  if (from_object == object_map.end() && !from_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

  auto to_object = object_map.find(to_object_sv);
  if (to_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

  // Compute offset base on object map
  if (!from_element_sv.empty())
    from_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_offset;

  if (!to_element_sv.empty())
  {
    to_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_offset;

    ROS_ERROR_STREAM("to_element_sv = " << to_element_sv);
    ROS_ERROR_STREAM("\n" << to_offset.matrix());
  }

  ROS_WARN_STREAM("to_offset = \n" << to_offset.matrix());

  // get container
  auto container = to_object->second->getElement<sodf::elements::Container>(std::string(to_element_sv));
  if (!container)
    throw std::runtime_error("Cannot find container element: " + std::string(to_element_sv));

  return container;
}

AspirateDispenseBase::AspirateDispenseBase(const std::string& planning_group,                                   //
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

void AspirateDispenseBase::setupNoContact(moveit::task_constructor::ContainerBase& container,                //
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
                                          double retreat)
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_token = from.substr(0, from.find(delimiter));
  std::string to_token = to.substr(0, to.find(delimiter));

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    /// Allow collisions
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (post approach)");
    stage->allowCollisions(to_token, from_token, true);

    pre_approach_wrapper->insertStageAfter(std::move(stage));
  }

  // Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    /// Disallow collisions
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "disallow collision (post pre-retreat)");
    stage->allowCollisions(to_token, from_token, false);

    pre_retreat_wrapper->insertStageAfter(std::move(stage));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  approachRetreat(container,                         //
                  solver,                            //
                  "aspirate_liquid_sequence",        //
                  planning_group_,                   //
                  planning_end_effector_,            //
                  from,                              //
                  from_offset,                       //
                  to,                                //
                  to_offset,                         //
                  pre_approach,                      //
                  approach,                          //
                  pre_retreat,                       //
                  retreat,                           //
                  std::move(pipette_command_stage),  //
                  std::move(move_to_wrapper),        //
                  std::move(pre_approach_wrapper),   //
                  std::move(approach_wrapper),       //
                  std::move(pre_retreat_wrapper),    //
                  std::move(retreat_wrapper));       //
}
void AspirateDispenseBase::setupInContactv2(moveit::task_constructor::ContainerBase& container,                //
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
                                            ApproachContactForce contact)
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_token = from.substr(0, from.find(delimiter));
  std::string to_token = to.substr(0, to.find(delimiter));

  // Move To Start
  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    /// Allow collisions
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (post approach)");
    stage->allowCollisions(to_token, from_token, true);

    pre_approach_wrapper->insertStageAfter(std::move(stage));
  }

  /// Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* approach_wrapper_ptr = approach_wrapper.get();

    auto parameters = ApplyWrenchParameters(ft_sensor_id_.send_command,                  //
                                            cartesian_feedback_id_.start,                //
                                            cartesian_force_controller_id_.start,        //
                                            cartesian_force_controller_id_.send_wrench,  //
                                            cartesian_feedback_id_.send_goal,            //
                                            cartesian_force_controller_name_,            //
                                            from,                                        // offset_to_base
                                            robot_base_link_,                            // base_link
                                            robot_eef_link_,                             // eef_link
                                            from,                                        //
                                            from_offset,                                 //
                                            from_offset);                                // eef_offset

    // Controller Config
    parameters.controller_config.error_scale = contact.error_scale;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.025;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    double target_wrench = contact.target_force;
    double wrench_feedback = contact.target_force_feedback;

    parameters.controller_target_wrench.wrench.force.x = target_wrench;

    // Wait until feedback is reached
    parameters.feedback_wrench_goal.topic_name = controller_feedback_topics_.sensor_wrench;
    parameters.feedback_wrench_goal.check_force_x = true;
    parameters.feedback_wrench_goal.goal.wrench.force.x =
        wrench_feedback;  // Must be a little lower then the traget wrench

    applyWrench(approach_wrapper_ptr, parameters);

    // stop only the feedback
    stopWrench(approach_wrapper_ptr,  //
               "",                    // CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP
               "",                    // CTRL_ID_ROBOT_SEND_WRENCH
               cartesian_feedback_id_.stop);
  }

  /// Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* pre_retreat_wrapper_ptr = pre_retreat_wrapper.get();

    auto parameters =
        ApplyWrenchParameters("",  // CTRL_ID_FTS
                              cartesian_feedback_id_.start,
                              "",  // CTRL_ID_ROBOT_CARTESIAN_FORCE_START
                              cartesian_force_controller_id_.send_wrench, cartesian_feedback_id_.send_goal,
                              cartesian_force_controller_name_, to, robot_base_link_, from, to, to_offset, to_offset);

    // Controller Config
    parameters.controller_config.error_scale = contact.error_scale;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.025;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    double target_wrench = -contact.target_force;
    double feedback_pose = -pre_retreat;

    parameters.controller_target_wrench.wrench.force.x = target_wrench;

    // Wait until feedback is reached
    parameters.feedback_relative_pose_goal.topic_name = controller_feedback_topics_.pose;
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
                                                         cartesian_force_controller_id_.send_wrench, target_wrench);

      pre_retreat_wrapper->insertStageBefore(std::move(stage));
    }

    stopWrench(pre_retreat_wrapper_ptr, cartesian_force_controller_id_.stop, cartesian_force_controller_id_.send_wrench,
               cartesian_feedback_id_.stop);

    /// Post end-trajectory Move to Joint Constraint
    {
      double max_distance = 0.8;

      auto callback =
          move_to_solution::moveToEndTrajectory(move_to_solution_id_.end_trajectory, planning_group_, max_distance);
      pre_retreat_wrapper->insertCallback(callback);
    }

    /// Disallow collisions
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "disallow collision (post pre-retreat)");
    stage->allowCollisions(to_token, from_token, false);

    pre_retreat_wrapper->insertStageAfter(std::move(stage));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  approachRetreat(container,                         //
                  solver,                            //
                  "aspirate_liquid_sequence",        //
                  planning_group_,                   //
                  planning_end_effector_,            //
                  from,                              //
                  from_offset,                       //
                  to,                                //
                  to_offset,                         //
                  pre_approach,                      //
                  approach,                          //
                  pre_retreat,                       //
                  retreat,                           //
                  std::move(pipette_command_stage),  //
                  std::move(move_to_wrapper),        //
                  std::move(pre_approach_wrapper),   //
                  std::move(approach_wrapper),       //
                  std::move(pre_retreat_wrapper),    //
                  std::move(retreat_wrapper));       //
}

void AspirateDispenseBase::setupInContact(moveit::task_constructor::ContainerBase& container,                //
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
                                          ApproachContactForce contact)                                      //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_token = from.substr(0, from.find(delimiter));
  std::string to_token = to.substr(0, to.find(delimiter));

  // Move To Start
  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    /// Allow collisions
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (post approach)");
    stage->allowCollisions(to_token, from_token, true);
    stage->allowCollisions("thermocycler", from_token, true);
    stage->allowCollisions("tube_rack", from_token, true);

    pre_approach_wrapper->insertStageAfter(std::move(stage));
  }

  /// Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* approach_wrapper_ptr = approach_wrapper.get();

    auto parameters = ApplyWrenchParameters(ft_sensor_id_.send_command,                  //
                                            cartesian_feedback_id_.start,                //
                                            cartesian_force_controller_id_.start,        //
                                            cartesian_force_controller_id_.send_wrench,  //
                                            cartesian_feedback_id_.send_goal,            //
                                            cartesian_force_controller_name_,            //
                                            from,                                        // offset_to_base
                                            robot_base_link_,                            // base_link
                                            robot_eef_link_,                             // eef_link
                                            from,                                        //
                                            from_offset,                                 //
                                            from_offset);                                // eef_offset

    // Controller Config
    parameters.controller_config.error_scale = contact.error_scale;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.025;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    double target_wrench = contact.target_force;
    double wrench_feedback = contact.target_force_feedback;

    parameters.controller_target_wrench.wrench.force.x = target_wrench;

    // Wait until feedback is reached
    parameters.feedback_wrench_goal.topic_name = controller_feedback_topics_.sensor_wrench;
    parameters.feedback_wrench_goal.check_force_x = true;
    parameters.feedback_wrench_goal.goal.wrench.force.x =
        wrench_feedback;  // Must be a little lower then the traget wrench

    applyWrench(approach_wrapper_ptr, parameters);

    // stop everything
    stopWrench(approach_wrapper_ptr,                        //
               cartesian_force_controller_id_.stop,         // CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP
               cartesian_force_controller_id_.send_wrench,  // CTRL_ID_ROBOT_SEND_WRENCH
               cartesian_feedback_id_.stop);
  }

  /// Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* pre_retreat_wrapper_ptr = pre_retreat_wrapper.get();

    /// Post end-trajectory Move to Joint Constraint
    {
      mimik_task_msgs::MtcTask task_msg;
      task_msg.containers.emplace_back();

      auto& serial_msg = task_msg.containers.back();
      serial_msg.id = serial_msg.SERIAL;

      /// Move Relative upwards by small amount
      {
        auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
            "Move Relative Above Bottom Container", solver);

        geometry_msgs::Vector3Stamped direction;
        direction.header.frame_id = to;
        direction.vector.x = -contact.retreat_offset;
        stage->setDirection(direction);
        stage->setDirectionOffset(to_offset);
        stage->setGroup("eef_pipette");
        stage->setIKFrame("pipette_tcp");

        passthrough_controllers::executeTrajectory(stage->properties(), "joint_position_controller");

        // Serialize stage
        serial_msg.stages.emplace_back();
        auto& stage_msg = serial_msg.stages.back();
        stage_msg.id = 0;
        stage_msg.name = stage->name();

        stage->properties().fillMsgs(stage_msg.properties);
      }

      /// Pipette Command (can be a stage or a serial container
      {
        auto container = dynamic_cast<moveit::task_constructor::ContainerBase*>(pipette_command_stage.get());

        if (container)
        {
          // container
          auto stage_cb = [&serial_msg](const moveit::task_constructor::Stage& stage, unsigned int) {
            serial_msg.stages.emplace_back();

            auto& stage_msg = serial_msg.stages.back();
            stage_msg.id = 1;
            stage_msg.name = stage.name();
            stage.properties().fillMsgs(stage_msg.properties);
            std::cout << stage.name() << std::endl;
            return true;
          };

          container->traverseChildren(stage_cb);

          // container
        }
        else
        {
          // is a stage
          serial_msg.stages.emplace_back();
          auto& stage_msg = serial_msg.stages.back();
          stage_msg.id = 1;
          stage_msg.name = pipette_command_stage->name();

          pipette_command_stage->properties().fillMsgs(stage_msg.properties);
        }
      }

      /// Move Relative upwards by pre_retreat distance
      if (contact.retreat_offset != 0.0)
      {
        auto stage =
            std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative Pre-Retreat", solver);

        geometry_msgs::Vector3Stamped direction;
        direction.header.frame_id = to;
        direction.vector.x = -(pre_retreat - contact.retreat_offset);
        stage->setDirection(direction);
        stage->setDirectionOffset(to_offset);
        stage->setGroup("eef_pipette");
        stage->setIKFrame("pipette_tcp");

        passthrough_controllers::executeTrajectory(stage->properties(), "joint_position_controller");

        // Serialize stage
        serial_msg.stages.emplace_back();
        auto& stage_msg = serial_msg.stages.back();
        stage_msg.id = 0;
        stage_msg.name = stage->name();

        stage->properties().fillMsgs(stage_msg.properties);
      }

      double max_distance = 0.8;

      auto callback = move_to_solution::moveToEndTrajectory(move_to_solution_id_.end_trajectory, planning_group_,
                                                            max_distance, task_msg);
      pre_retreat_wrapper->insertCallback(callback);
    }
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    /// Disallow collisions
    {
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
          "disallow collision (post pre-retreat)");
      stage->allowCollisions(to_token, from_token, false);
      stage->allowCollisions("thermocycler", from_token, false);
      stage->allowCollisions("tube_rack", from_token, false);

      retreat_wrapper->insertStageBefore(std::move(stage));
    }

    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  approachRetreat(container,                        //
                  solver,                           //
                  "aspirate_liquid_sequence",       //
                  planning_group_,                  //
                  planning_end_effector_,           //
                  from,                             //
                  from_offset,                      //
                  to,                               //
                  to_offset,                        //
                  pre_approach,                     //
                  approach,                         //
                  pre_retreat,                      //
                  retreat,                          //
                  nullptr,                          //
                  std::move(move_to_wrapper),       //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //
}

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

  : AspirateDispenseBase(planning_group, planning_end_effector, robot_base_link, robot_eef_link,
                         cartesian_force_controller_name, joint_position_controller_id, cartesian_force_controller_id,
                         ft_sensor_id, pipette_id, cartesian_feedback_id, move_to_solution_id)
{
}

void AspirateLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)
{
  std::size_t up_down = (back_and_forth == 0) ? 0 : back_and_forth * 2 + 1;

  auto post_approach_stage =
      pipette_p200::aspirateVolume("aspirate_liquid", pipette_id_.send_command, volume, speed, up_down);

  AspirateDispenseBase::setupNoContact(container,                       //
                                       monitoring_stage_ptr,            //
                                       std::move(post_approach_stage),  //
                                       solver,                          //
                                       from,                            //
                                       from_offset,                     //
                                       to,                              //
                                       to_offset,                       //
                                       pre_approach,                    //
                                       approach,                        //
                                       pre_retreat,                     //
                                       retreat);
}

void AspirateLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)                                     //
{
  setupNoContact(container,             //
                 monitoring_stage_ptr,  //
                 solver,                //
                 object_map,            //
                 from,                  //
                 from_offset,           //
                 to,                    //
                 to_offset,             //
                 0.0,                   //
                 pre_approach,          //
                 approach,              //
                 pre_retreat,           //
                 retreat,               //
                 volume,                //
                 speed,                 //
                 back_and_forth);
}

void AspirateLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)                                     //
{
  setupNoContact(container,                      //
                 monitoring_stage_ptr,           //
                 solver,                         //
                 object_map,                     //
                 from,                           //
                 from_offset,                    //
                 to,                             //
                 Eigen::Isometry3d::Identity(),  //
                 distance_below_liquid,          //
                 pre_approach,                   //
                 approach,                       //
                 pre_retreat,                    //
                 retreat,                        //
                 volume,                         //
                 speed,                          //
                 back_and_forth);
}

void AspirateLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  // modify offset to compensate height of current volume
  double si_volume = volume * 0.001;
  double volume_height = element_container->getHeightFromRemovingVolume(si_volume) - distance_below_liquid;

  if (volume_height >= 0)
    to_element_offset.translate(Eigen::Vector3d(-volume_height, 0, 0));

  to_element_offset = to_element_offset * to_offset;

  setupNoContact(container,                    //
                 monitoring_stage_ptr,         //
                 solver,                       //
                 std::string(from_object_sv),  //
                 from_element_offset,          //
                 std::string(to_object_sv),    //
                 to_element_offset,            //
                 pre_approach,                 //
                 approach,                     //
                 pre_retreat,                  //
                 retreat,                      //
                 volume,                       //
                 speed,                        //
                 back_and_forth);

  element_container->removeVolume(si_volume);
}

void AspirateLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)

{
  std::size_t up_down = (back_and_forth == 0) ? 0 : back_and_forth * 2 + 1;
  auto post_approach_stage =
      pipette_p200::aspirateVolume("aspirate_liquid", pipette_id_.send_command, volume, speed, up_down);

  AspirateDispenseBase::setupInContact(container,                       //
                                       monitoring_stage_ptr,            //
                                       std::move(post_approach_stage),  //
                                       solver,                          //
                                       from,                            //
                                       from_offset,                     //
                                       to,                              //
                                       to_offset,                       //
                                       pre_approach,                    //
                                       approach,                        //
                                       pre_retreat,                     //
                                       retreat,                         //
                                       contact);
}

void AspirateLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  to_element_offset = to_element_offset * to_offset;

  setupInContact(container,                    //
                 monitoring_stage_ptr,         //
                 solver,                       //
                 std::string(from_object_sv),  //
                 from_element_offset,          //
                 std::string(to_object_sv),    //
                 to_element_offset,            //
                 pre_approach,                 //
                 approach,                     //
                 pre_retreat,                  //
                 retreat,                      //
                 contact,                      //
                 volume,                       //
                 speed,                        //
                 back_and_forth);

  double si_volume = volume * 0.001;
  element_container->removeVolume(si_volume);
}

void AspirateLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)                                     //

{
  setupAlternate(container,                  //
                 monitoring_stage_ptr,       //
                 solver,                     //
                 object_map,                 //
                 from,                       //
                 from_offset,                //
                 to,                         //
                 to_offset,                  //
                 0.0,                        //
                 min_distance_above_bottom,  //
                 pre_approach,               //
                 approach,                   //
                 pre_retreat,                //
                 retreat,                    //
                 contact,                    //
                 volume,                     //
                 speed,                      //
                 back_and_forth);
}

void AspirateLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)                                     //
{
  setupAlternate(container,                      //
                 monitoring_stage_ptr,           //
                 solver,                         //
                 object_map,                     //
                 from,                           //
                 from_offset,                    //
                 to,                             //
                 Eigen::Isometry3d::Identity(),  //
                 distance_below_liquid,          //
                 min_distance_above_bottom,      //
                 pre_approach,                   //
                 approach,                       //
                 pre_retreat,                    //
                 retreat,                        //
                 contact,                        //
                 volume,                         //
                 speed,                          //
                 back_and_forth);
}

void AspirateLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    std::size_t back_and_forth)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  // modify offset to compensate height of current volume
  double si_volume = volume * 0.001;

  double target_height = element_container->getHeightFromRemovingVolume(si_volume) - distance_below_liquid;

  if (target_height < min_distance_above_bottom)
  {
    ROS_INFO("force control");
    to_element_offset = to_element_offset * to_offset;

    // force control
    setupInContact(container,                    //
                   monitoring_stage_ptr,         //
                   solver,                       //
                   std::string(from_object_sv),  //
                   from_element_offset,          //
                   std::string(to_object_sv),    //
                   to_element_offset,            //
                   pre_approach,                 //
                   approach,                     //
                   pre_retreat,                  //
                   retreat,                      //
                   contact,                      //
                   volume,                       //
                   speed,                        //
                   back_and_forth);
  }
  else
  {
    ROS_INFO("position control");
    // position control
    to_element_offset.translate(Eigen::Vector3d(-target_height, 0, 0));
    to_element_offset = to_element_offset * to_offset;

    setupNoContact(container,                    //
                   monitoring_stage_ptr,         //
                   solver,                       //
                   std::string(from_object_sv),  //
                   from_element_offset,          //
                   std::string(to_object_sv),    //
                   to_element_offset,            //
                   pre_approach,                 //
                   approach,                     //
                   pre_retreat,                  //
                   retreat,                      //
                   volume,                       //
                   speed,                        //
                   back_and_forth);
  }

  element_container->removeVolume(si_volume);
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

  : AspirateDispenseBase(planning_group, planning_end_effector, robot_base_link, robot_eef_link,
                         cartesian_force_controller_name, joint_position_controller_id, cartesian_force_controller_id,
                         ft_sensor_id, pipette_id, cartesian_feedback_id, move_to_solution_id)
{
}

moveit::task_constructor::Stage::pointer createPipetteStage(const std::string& pipette_id,   //
                                                            double dispense_volume,          //
                                                            double dispense_speed,           //
                                                            double mix_volume,               //
                                                            double mix_speed,                //
                                                            std::size_t mix_back_and_forth,  //
                                                            bool dispense_all)
{
  moveit::task_constructor::Stage::pointer post_approach_stage{ nullptr };

  if (dispense_all && mix_back_and_forth == 0)
  {
    post_approach_stage = pipette_p200::moveToSecondStop("dispense_liquid", pipette_id, dispense_speed);
  }
  else if (dispense_all && mix_back_and_forth != 0)
  {
    auto serial = std::make_unique<moveit::task_constructor::SerialContainer>("");

    // dispense volume
    {
      auto stage = pipette_p200::dispenseVolume("dispense_liquid", pipette_id, dispense_volume, dispense_speed);
      serial->add(std::move(stage));
    }

    // mix volume (aspirate+dispense and finish on aspirate)
    {
      std::size_t back_and_forth_seq = 2 * mix_back_and_forth - 1;

      auto stage = pipette_p200::aspirateVolume("mix_liquid", pipette_id, mix_volume, mix_speed, back_and_forth_seq);
      serial->add(std::move(stage));
    }

    // dispense all volume
    {
      auto stage = pipette_p200::moveToSecondStop("dispense_liquid", pipette_id, dispense_speed);
      serial->add(std::move(stage));
    }
    post_approach_stage = std::move(serial);
  }
  else if (!dispense_all && mix_back_and_forth == 0)
  {
    post_approach_stage = pipette_p200::dispenseVolume("dispense_liquid", pipette_id, dispense_volume, dispense_speed);
  }
  else
  {
    auto serial = std::make_unique<moveit::task_constructor::SerialContainer>("");

    // dispense volume
    {
      auto stage = pipette_p200::dispenseVolume("dispense_liquid", pipette_id, dispense_volume, dispense_speed);
      serial->add(std::move(stage));
    }

    // mix volume (aspirate+dispense)
    {
      std::size_t back_and_forth_seq = 2 * mix_back_and_forth;

      auto stage = pipette_p200::aspirateVolume("mix_liquid", pipette_id, mix_volume, mix_speed, back_and_forth_seq);
      serial->add(std::move(stage));
    }

    post_approach_stage = std::move(serial);
  }

  return std::move(post_approach_stage);
}

void DispenseLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)

{
  moveit::task_constructor::Stage::pointer post_approach_stage = createPipetteStage(
      pipette_id_.send_command, volume, speed, mix_volume, mix_speed, mix_back_and_forth, dispense_all);

  AspirateDispenseBase::setupNoContact(container,                       //
                                       monitoring_stage_ptr,            //
                                       std::move(post_approach_stage),  //
                                       solver,                          //
                                       from,                            //
                                       from_offset,                     //
                                       to,                              //
                                       to_offset,                       //
                                       pre_approach,                    //
                                       approach,                        //
                                       pre_retreat,                     //
                                       retreat);
}

void DispenseLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
}

void DispenseLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
}

void DispenseLiquid::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  // modify offset to compensate height of current volume
  double si_volume = volume * 0.001;
  double target_height = element_container->getCurrentHeight() - distance_below_liquid;

  if (target_height >= 0)
    to_element_offset.translate(Eigen::Vector3d(-target_height, 0, 0));

  to_element_offset = to_element_offset * to_offset;

  setupNoContact(container,                    //
                 monitoring_stage_ptr,         //
                 solver,                       //
                 std::string(from_object_sv),  //
                 from_element_offset,          //
                 std::string(to_object_sv),    //
                 to_element_offset,            //
                 pre_approach,                 //
                 approach,                     //
                 pre_retreat,                  //
                 retreat,                      //
                 volume,                       //
                 speed,                        //
                 mix_volume,                   //
                 mix_speed,                    //
                 mix_back_and_forth,           //
                 dispense_all);

  element_container->removeVolume(si_volume);
}

void DispenseLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)

{
  moveit::task_constructor::Stage::pointer post_approach_stage = createPipetteStage(
      pipette_id_.send_command, volume, speed, mix_volume, mix_speed, mix_back_and_forth, dispense_all);

  AspirateDispenseBase::setupInContact(container,                       //
                                       monitoring_stage_ptr,            //
                                       std::move(post_approach_stage),  //
                                       solver,                          //
                                       from,                            //
                                       from_offset,                     //
                                       to,                              //
                                       to_offset,                       //
                                       pre_approach,                    //
                                       approach,                        //
                                       pre_retreat,                     //
                                       retreat,                         //
                                       contact);
}

void DispenseLiquid::setupInContact(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  to_element_offset = to_element_offset * to_offset;

  setupInContact(container,                    //
                 monitoring_stage_ptr,         //
                 solver,                       //
                 std::string(from_object_sv),  //
                 from_element_offset,          //
                 std::string(to_object_sv),    //
                 to_element_offset,            //
                 pre_approach,                 //
                 approach,                     //
                 pre_retreat,                  //
                 retreat,                      //
                 contact,                      //
                 volume,                       //
                 speed,                        //
                 mix_volume,                   //
                 mix_speed,                    //
                 mix_back_and_forth,           //
                 dispense_all);

  double si_volume = volume * 0.001;
  element_container->removeVolume(si_volume);
}
void DispenseLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
  setupAlternate(container,                      //
                 monitoring_stage_ptr,           //
                 solver,                         //
                 object_map,                     //
                 from,                           //
                 from_offset,                    //
                 to,                             //
                 Eigen::Isometry3d::Identity(),  //
                 distance_below_liquid,          //
                 min_distance_above_bottom,      //
                 pre_approach,                   //
                 approach,                       //
                 pre_retreat,                    //
                 retreat,                        //
                 contact,                        //
                 volume,                         //
                 speed,                          //
                 mix_volume,                     //
                 mix_speed,                      //
                 mix_back_and_forth,             //
                 dispense_all);
}

void DispenseLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)
{
  setupAlternate(container,                  //
                 monitoring_stage_ptr,       //
                 solver,                     //
                 object_map,                 //
                 from,                       //
                 from_offset,                //
                 to,                         //
                 to_offset,                  //
                 0.0,                        //
                 min_distance_above_bottom,  //
                 pre_approach,               //
                 approach,                   //
                 pre_retreat,                //
                 retreat,                    //
                 contact,                    //
                 volume,                     //
                 speed,                      //
                 mix_volume,                 //
                 mix_speed,                  //
                 mix_back_and_forth,         //
                 dispense_all);
}

void DispenseLiquid::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                    double mix_volume,                                              //
                                    double mix_speed,                                               //
                                    std::size_t mix_back_and_forth,                                 //
                                    bool dispense_all)

{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  Eigen::Isometry3d from_element_offset = from_offset;
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  auto element_container = computeOffsets(object_map,           //
                                          from_object_sv,       //
                                          from_element_sv,      //
                                          to_object_sv,         //
                                          to_element_sv,        //
                                          from_element_offset,  //
                                          to_element_offset);

  double si_volume = volume * 0.001;
  double target_height = element_container->getCurrentHeight() - distance_below_liquid;

  if (target_height < min_distance_above_bottom)
  {
    // force control
    to_element_offset = to_element_offset * to_offset;
    setupInContact(container,
                   monitoring_stage_ptr,         //
                   solver,                       //
                   std::string(from_object_sv),  //
                   from_element_offset,          //
                   std::string(to_object_sv),    //
                   to_element_offset,            //
                   pre_approach,                 //
                   approach,                     //
                   pre_retreat,                  //
                   retreat,                      //
                   contact,                      //
                   volume,                       //
                   speed,                        //
                   mix_volume,                   //
                   mix_speed,                    //
                   mix_back_and_forth,           //
                   dispense_all);
  }
  else
  {
    // position control
    to_element_offset.translate(Eigen::Vector3d(-target_height, 0, 0));
    to_element_offset = to_element_offset * to_offset;
    setupNoContact(container,                    //
                   monitoring_stage_ptr,         //
                   solver,                       //
                   std::string(from_object_sv),  //
                   from_element_offset,          //
                   std::string(to_object_sv),    //
                   to_element_offset,            //
                   pre_approach,                 //
                   approach,                     //
                   pre_retreat,                  //
                   retreat,                      //
                   volume,                       //
                   speed,                        //
                   mix_volume,                   //
                   mix_speed,                    //
                   mix_back_and_forth,           //
                   dispense_all);
  }

  element_container->removeVolume(si_volume);
}

}  // namespace task_builder
}  // namespace mimik
