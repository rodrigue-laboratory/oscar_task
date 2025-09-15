#include <mimik/task_builder/system/insert.h>

#include <mimik/task_builder/definitions.h>

#include <mimik/task_builder/primitive/insert_object.h>
#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/robot/move_to_solution.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/system/apply_wrench.h>

#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>

namespace mimik {
namespace task_builder {

/// Position only control
/* void insertTipToPipette(moveit::task_constructor::ContainerBase& container, */
/*                         const JointPositionControllerID& joint_position_controller_id); */

InsertTipToPipette::InsertTipToPipette(const std::string& planning_group,                                   //
                                       const std::string& planning_end_effector,                            //
                                       const std::string& robot_base_link,                                  //
                                       const robot_state::RobotState& start_state,                          //
                                       const std::string& cartesian_force_controller_name,                  //
                                       const JointPositionControllerID& joint_position_controller_id,       //
                                       const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                                       const RobotiqSensorFT300ID& ft_sensor_id,                            //
                                       const CartesianFeedbackID& cartesian_feedback_id,                    //
                                       const MoveToSolutionID& move_to_solution_id,
                                       const std::vector<std::string>& eef_touch_links)

  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , robot_base_link_(robot_base_link)
  , start_state_(start_state)
  , cartesian_force_controller_name_(cartesian_force_controller_name)
  , joint_position_controller_id_(joint_position_controller_id)
  , cartesian_force_controller_id_(cartesian_force_controller_id)
  , ft_sensor_id_(ft_sensor_id)
  , cartesian_feedback_id_(cartesian_feedback_id)
  , move_to_solution_id_(move_to_solution_id)
  , controller_feedback_topics_(fzi_cartesian_controllers::fillStateFeedbackTopics(cartesian_force_controller_name_))
  , eef_touch_links_(eef_touch_links)
{
}

void InsertTipToPipette::setupInContact(moveit::task_constructor::ContainerBase& container,
                                        moveit::task_constructor::Stage* monitoring_stage_ptr,
                                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                        const std::string& from, const std::string& to, const std::string& to_parent)
{
  double angle_delta = 2 * M_PI / 1.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.1;
  double insert_distance = 0.006;  // Need to be closed to compensate for force controller deviation
                                   // due to load balancer trigerring ...
  // double pre_retreat_distance = 0.045 + 0.005;  // remove tip from rack + 5mm offset
  double pre_retreat_distance = insert_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.1;

  auto to_offset = Eigen::Isometry3d::Identity();
  auto from_offset = Eigen::Isometry3d::Identity();

  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_token = from.substr(0, from.find(delimiter));
  std::string to_token = to.substr(0, to.find(delimiter));

  NamePairs attached_object_names{
    { to_token, from_token },
  };
  NamePairs allow_collision_names{ { to_parent, to_token } };
  NamePairs disallow_collision_names = allow_collision_names;

  for (const auto& link : eef_touch_links_)
  {
    allow_collision_names.push_back({ to_token, link });
  }

  /// Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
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
                                            from,                                        //
                                            robot_base_link_,                            //
                                            from,                                        //
                                            from,                                        //
                                            Eigen::Isometry3d::Identity(),               //
                                            Eigen::Isometry3d::Identity());              //

    // Controller Config
    parameters.controller_config.error_scale = 0.1;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.05;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.002;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.002;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Target wrench
    parameters.controller_target_wrench.wrench.force.x = 20;

    // Wait until feedback is reached
    parameters.feedback_wrench_goal.topic_name = controller_feedback_topics_.sensor_wrench;
    parameters.feedback_wrench_goal.check_force_x = true;
    parameters.feedback_wrench_goal.goal.wrench.force.x = 18;  // Must be a little lower then the traget wrench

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

    auto parameters = ApplyWrenchParameters("",                            // CTRL_ID_FTS
                                            cartesian_feedback_id_.start,  //
                                            "",                            // CTRL_ID_ROBOT_CARTESIAN_FORCE_START
                                            cartesian_force_controller_id_.send_wrench,  //
                                            cartesian_feedback_id_.send_goal,            //
                                            cartesian_force_controller_name_,            //
                                            to,                                          //
                                            robot_base_link_,                            //
                                            from,                                        //
                                            to,                                          //
                                            Eigen::Isometry3d::Identity(),               //
                                            Eigen::Isometry3d::Identity());              //

    // Controller Config
    parameters.controller_config.error_scale = 0.2;

    // Target wrench
    parameters.controller_target_wrench.wrench.force.x = -20;

    // Wait until feedback is reached
    parameters.feedback_relative_pose_goal.topic_name = controller_feedback_topics_.pose;
    parameters.feedback_relative_pose_goal.check_position_x = true;
    parameters.feedback_relative_pose_goal.goal.pose.position.x = -pre_retreat_distance;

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
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  insertAttachObject(container,               //
                     monitoring_stage_ptr,    //
                     solver,                  //
                     "insert object",         //
                     planning_group_,         //
                     planning_end_effector_,  //
                     from,                    //
                     from_offset,
                     to,                               //
                     to_offset,                        //
                     angle_delta,                      //
                     pre_approach_min_distance,        //
                     pre_approach_max_distance,        //
                     insert_distance,                  //
                     pre_retreat_distance,             //
                     retreat_min_distance,             //
                     retreat_max_distance,             //
                     allow_collision_names,            //
                     disallow_collision_names,         //
                     attached_object_names,            //
                     nullptr,                          //
                     std::move(pre_approach_wrapper),  //
                     std::move(approach_wrapper),      //
                     std::move(pre_retreat_wrapper),   //
                     std::move(retreat_wrapper));      //
}

void InsertTipToPipette::setupNoContact(moveit::task_constructor::ContainerBase& container,
                                        moveit::task_constructor::Stage* monitoring_stage_ptr,
                                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                        const std::string& from, const std::string& to, const std::string& to_parent)
{
  double angle_delta = 2 * M_PI / 1.0;
  double pre_approach_min_distance = 0.06;
  double pre_approach_max_distance = 0.2;
  double insert_distance = 0.006;  // Need to be closed to compensate for force controller deviation
                                   // due to load balancer trigerring ...
  // double pre_retreat_distance = 0.045 + 0.005;  // remove tip from rack + 5mm offset
  double pre_retreat_distance = insert_distance;
  double retreat_min_distance = 0.04;
  double retreat_max_distance = 0.2;

  auto object_offset = Eigen::Isometry3d::Identity();

  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_token = from.substr(0, from.find(delimiter));
  std::string to_token = to.substr(0, to.find(delimiter));

  NamePairs attached_object_names{
    { to_token, from_token },
  };
  NamePairs allow_collision_names{ { to_parent, to_token } };
  NamePairs disallow_collision_names = allow_collision_names;

  for (const auto& link : eef_touch_links_)
  {
    allow_collision_names.push_back({ to_token, link });
  }

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  insertAttachObject(container,                        //
                     solver,                           //
                     "insert object",                  //
                     planning_group_,                  //
                     planning_end_effector_,           //
                     from,                             //
                     Eigen::Isometry3d::Identity(),    //
                     to,                               //
                     Eigen::Isometry3d::Identity(),    //
                     pre_approach_max_distance,        //
                     insert_distance,                  //
                     pre_retreat_distance,             //
                     retreat_max_distance,             //
                     allow_collision_names,            //
                     disallow_collision_names,         //
                     attached_object_names,            //
                     nullptr,                          //
                     std::move(move_to_wrapper),       //
                     std::move(pre_approach_wrapper),  //
                     std::move(approach_wrapper),      //
                     std::move(pre_retreat_wrapper),   //
                     std::move(retreat_wrapper));      //
}

void InsertTipToPipette::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                                        moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                        sodf::ObjectMap& object_map,                                    //
                                        const std::string& from,                                        //
                                        const std::string& to,                                          //
                                        double pre_approach,                                            //
                                        double approach,                                                //
                                        double pre_retreat,                                             //
                                        double retreat)
{
  setupNoContact(container,                      //
                 monitoring_stage_ptr,           //
                 solver,                         //
                 object_map,                     //
                 from,                           //
                 Eigen::Isometry3d::Identity(),  //
                 to,                             //
                 Eigen::Isometry3d::Identity(),  //
                 pre_approach,                   //
                 approach,                       //
                 pre_retreat,                    //
                 retreat);
}

void InsertTipToPipette::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                        double retreat)

{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  // find objects
  auto from_object = object_map.find(from_object_sv);
  if (from_object == object_map.end() && !from_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

  auto to_object = object_map.find(to_object_sv);
  if (to_object == object_map.end() && !to_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

  // Compute offset base on object map
  Eigen::Isometry3d from_frame_offset = from_offset;
  Eigen::Isometry3d to_frame_offset = to_offset;

  if (!from_element_sv.empty())
    from_frame_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_frame_offset;
  if (!to_element_sv.empty())
    to_frame_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_frame_offset;

  auto object_offset = Eigen::Isometry3d::Identity();

  NamePairs attached_object_names{
    { std::string(to_object_sv), std::string(from_object_sv) },
  };

  NamePairs allow_collision_names{ { std::string(to_object_sv), to_object->second->parent()->id() } };
  NamePairs disallow_collision_names = allow_collision_names;

  for (const auto& link : eef_touch_links_)
  {
    allow_collision_names.push_back({ std::string(to_object_sv), link });
  }

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /// Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  insertAttachObject(container,                        //
                     solver,                           //
                     "insert object",                  //
                     planning_group_,                  //
                     planning_end_effector_,           //
                     std::string(from_object_sv),      //
                     from_frame_offset,                //
                     std::string(to_object_sv),        //
                     to_frame_offset,                  //
                     pre_approach,                     //
                     approach,                         //
                     pre_retreat,                      //
                     retreat,                          //
                     allow_collision_names,            //
                     disallow_collision_names,         //
                     attached_object_names,            //
                     nullptr,                          //
                     std::move(move_to_wrapper),       //
                     std::move(pre_approach_wrapper),  //
                     std::move(approach_wrapper),      //
                     std::move(pre_retreat_wrapper),   //
                     std::move(retreat_wrapper));      //
}

EjectTipToBin::EjectTipToBin(const std::string& planning_group,                              //
                             const std::string& planning_end_effector,                       //
                             const std::string& robot_eef_link,                              //
                             const JointPositionControllerID& joint_position_controller_id,  //
                             const MimikPipetteP200ControllerID& pipette_id)                 //
  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , robot_eef_link_(robot_eef_link)
  , joint_position_controller_id_(joint_position_controller_id)
  , pipette_id_(pipette_id)
{
}

void EjectTipToBin::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                                   moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                   const std::string& from,                                        //
                                   const std::string& to,                                          //
                                   double pre_approach,                                            //
                                   double approach,                                                //
                                   double pre_retreat,                                             //
                                   double retreat)
{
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
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  auto serial = std::make_unique<moveit::task_constructor::SerialContainer>("post approach");

  /// Eject Tip
  {
    auto stage = pipette_p200::ejectTip("eject tip", pipette_id_.send_command, 0.01);

    serial->add(std::move(stage));
  }

  approachRetreat(container,                        //
                  solver,                           //
                  "approach retreat",               //
                  planning_group_,                  //
                  planning_end_effector_,           //
                  from,                             //
                  to,                               //
                  pre_approach,                     //
                  approach,                         //
                  pre_retreat,                      //
                  retreat,                          //
                  std::move(serial),                //
                  std::move(move_to_wrapper),       //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //

  /// Detach tip from Robot
  std::string delimiter = "/";
  std::string from_token = from.substr(0, from.find(delimiter));
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Detach tip from robot");

    stage->detachObject(from_token, robot_eef_link_);

    container.add(std::move(stage));
  }

  /// Remove from planning scene
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Remove Tip from PS");

    stage->removeObject(from_token);

    container.add(std::move(stage));
  }
}

void EjectTipToBin::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                                   moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                   sodf::ObjectMap& object_map,                                    //
                                   const std::string& from,                                        //
                                   const std::string& to,                                          //
                                   double pre_approach,                                            //
                                   double approach,                                                //
                                   double pre_retreat,                                             //
                                   double retreat)
{
  setupNoContact(container,   //
                 solver,      //
                 object_map,  //
                 from,        //
                 Eigen::Isometry3d::Identity(),
                 to,  //
                 Eigen::Isometry3d::Identity(),
                 pre_approach,  //
                 approach,      //
                 pre_retreat,   //
                 retreat);
}

void EjectTipToBin::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                                   moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                   sodf::ObjectMap& object_map,                                    //
                                   const std::string& from,                                        //
                                   const Eigen::Isometry3d& from_offset,                           //
                                   const std::string& to,                                          //
                                   const Eigen::Isometry3d& to_offset,                             //
                                   double pre_approach,                                            //
                                   double approach,                                                //
                                   double pre_retreat,                                             //
                                   double retreat)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  // find objects
  auto from_object = object_map.find(from_object_sv);
  if (from_object == object_map.end() && !from_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

  auto to_object = object_map.find(to_object_sv);
  if (to_object == object_map.end() && !to_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

  // Compute offset base on object map
  Eigen::Isometry3d from_frame_offset = from_offset;
  Eigen::Isometry3d to_frame_offset = to_offset;

  if (!from_element_sv.empty())
    from_frame_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_frame_offset;
  if (!to_element_sv.empty())
    to_frame_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_frame_offset;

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
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  auto serial = std::make_unique<moveit::task_constructor::SerialContainer>("post approach");

  /// Eject Tip
  {
    auto stage = pipette_p200::ejectTip("eject tip", pipette_id_.send_command, 0.01);

    serial->add(std::move(stage));
  }

  approachRetreat(container,                        //
                  solver,                           //
                  "approach retreat",               //
                  planning_group_,                  //
                  planning_end_effector_,           //
                  std::string(from_object_sv),      //
                  from_frame_offset,                //
                  std::string(to_object_sv),        //
                  to_frame_offset,                  //
                  pre_approach,                     //
                  approach,                         //
                  pre_retreat,                      //
                  retreat,                          //
                  std::move(serial),                //
                  std::move(move_to_wrapper),       //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //

  /// Detach tip from Robot
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Detach tip from robot");

    stage->detachObject(std::string(from_object_sv), robot_eef_link_);

    container.add(std::move(stage));
  }

  /// Remove from planning scene
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Remove Tip from PS");

    stage->removeObject(std::string(from_object_sv));

    container.add(std::move(stage));
  }
}

}  // namespace task_builder
}  // namespace mimik
