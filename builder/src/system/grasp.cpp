#include <mimik/task_builder/system/grasp.h>

#include <mimik/task_builder/definitions.h>

#include <mimik/task_builder/primitive/insert_object.h>
#include <mimik/task_builder/primitive/grasp_object.h>
#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/robot/move_to_solution.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/robot/ur_robot_controllers.h>
#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/system/apply_wrench.h>

#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>

#include <sodf/object.h>
#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>
#include <robotiq_2f_gripper_control/conversion.h>
#include <mimik/task_builder/tool/robotiq_gripper_2f140.h>

namespace mimik {
namespace task_builder {

GraspObjectFromGripper::GraspObjectFromGripper(const std::string& planning_group,                              //
                                               const std::string& planning_end_effector,                       //
                                               const JointPositionControllerID& joint_position_controller_id,  //
                                               const RobotiqGripper2f140ID& gripper_id,
                                               const RobotSetPayloadID& set_payload_id)
  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , joint_position_controller_id_(joint_position_controller_id)
  , gripper_id_(gripper_id)
  , set_payload_id_(set_payload_id)
{
}

void GraspObjectFromGripper::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
                                            moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                            sodf::ObjectMap& object_map,                                    //
                                            const std::string& from,                                        //
                                            const std::string& to,                                          //
                                            const Eigen::Isometry3d& to_offset,                             //
                                            double approach,                                                //
                                            double retreat,                                                 //
                                            double grasp_speed,                                             //
                                            double grasp_force_scaling,                                     //
                                            double gap_offset)
{
  setupNoContact(container,                      //
                 solver,                         //
                 object_map,                     //
                 from,                           //
                 Eigen::Isometry3d::Identity(),  //
                 to,                             //
                 to_offset,                      //
                 approach,                       //
                 retreat,                        //
                 grasp_speed,                    //
                 grasp_force_scaling,            //
                 gap_offset);
}

void GraspObjectFromGripper::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                            double gap_offset)
{
  // split object and element
  std::string from_object_name, from_element_name;
  sodf::splitObjectElement(from, from_object_name, from_element_name);

  std::string to_object_name, to_element_name;
  sodf::splitObjectElement(to, to_object_name, to_element_name);

  auto to_object = object_map.find(to_object_name);
  if (to_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + to_object_name);

  // Compute offset base on object map
  Eigen::Isometry3d to_offset_object = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d from_offset_object = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  if (!to_element_name.empty())
    to_element_offset = to_object->second->displayInRootEigen(to_element_name);

  // get grasp element
  auto to_element = to_object->second->getElement<sodf::elements::Grasp>(to_element_name);
  if (!to_element)
    throw std::runtime_error("Cannot find element: " + to_element_name);

  // compute offset of the gripper wrt. the object gap size
  double gripper_offset = Robotiq2f140::compute_tcp_frame_offset(to_element->gapSize());  // eef -x axis
  from_offset_object.translate(Eigen::Vector3d(-gripper_offset, 0, 0));
  from_offset_object = from_offset_object * from_offset;

  // compute to_object_offset
  to_offset_object = to_element_offset * to_offset;

  NamePairs attached_object_names{
    { to_object_name, from_object_name },

  };
  NamePairs allow_collision_names{
    { "robotiq_2f140_right_fingertip_pad", to_object_name }, { "robotiq_2f140_left_fingertip_pad", to_object_name },
    // { "robotiq_2f140_right_fingertip", to_object_name },
    // { "robotiq_2f140_left_fingertip", to_object_name },
  };

  // allow collision with parent
  if (to_object->second->parent())
  {
    allow_collision_names.emplace_back("robotiq_2f140_right_fingertip_pad", to_object->second->parent()->id());
    allow_collision_names.emplace_back("robotiq_2f140_left_fingertip_pad", to_object->second->parent()->id());

    allow_collision_names.emplace_back(to_object->second->parent()->id(), to_object->second->id());
  }

  // allow + attach childrens
  if (!to_object->second->children().empty())
  {
    for (const auto& child : to_object->second->children())
    {
      allow_collision_names.emplace_back("robotiq_2f140_right_fingertip_pad", child->id());
      allow_collision_names.emplace_back("robotiq_2f140_left_fingertip_pad", child->id());

      attached_object_names.emplace_back(child->id(), from_object_name);
    }
  }

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  auto approach_wrapper = std::make_unique<StageWrapper>();
  auto retreat_wrapper = std::make_unique<StageWrapper>();

  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    {
      double pre_gap_relative = 0.015;
      if (to_element->type() == sodf::elements::GraspType::PARALLEL_INTERNAL)
        pre_gap_relative *= -1;

      double pre_gap_size = to_element->gapSize() + pre_gap_relative;

      // Clamp to min or max
      if (pre_gap_size < robotiq::gripper_2f140::MIN_GAP_SIZE)
        pre_gap_size = robotiq::gripper_2f140::MIN_GAP_SIZE;

      if (pre_gap_size > robotiq::gripper_2f140::MAX_GAP_SIZE)
        pre_gap_size = robotiq::gripper_2f140::MAX_GAP_SIZE;

      auto stage = robotiq::gripper_2f140::moveToGap("gripper MoveToGap" + std::to_string(pre_gap_size),
                                                     gripper_id_.send_command, pre_gap_size, 0.0, 0.25, 1.0);

      move_to_wrapper->insertStageBefore(std::move(stage));
    }
  }
  approach_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

  if (to_object->second->parent())
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (hand,object)");

    stage->allowCollisions("robotiq_2f140_left_fingertip_pad", to_object->second->parent()->id(), false);
    stage->allowCollisions("robotiq_2f140_right_fingertip_pad", to_object->second->parent()->id(), false);

    stage->allowCollisions(to_object->second->parent()->id(), to_object->second->id(), false);

    retreat_wrapper->insertStageAfter(std::move(stage));
  }

  // Grasp + update payload
  auto grasp_container = std::make_unique<moveit::task_constructor::SerialContainer>();
  {
    auto grasp_stage =
        robotiq::gripper_2f140::moveToGap("grasping object", gripper_id_.send_command, to_element->gapSize(),
                                          gap_offset, grasp_speed, grasp_force_scaling);

    grasp_container->add(std::move(grasp_stage));

    // compute COG
    std::vector<geometry_msgs::InertiaStamped> inertias;

    for (const auto& pair : attached_object_names)
    {
      auto& object_id = pair.first;

      auto object = object_map.find(object_id);
      if (object == object_map.end())
        throw std::runtime_error("Cannot find atached object: " + object_id);

      inertias.emplace_back(object->second->inertia());
    }

    auto payload_stage = ur_robot_controllers::setPayload("update CoM", set_payload_id_.send_command, inertias,
                                                          ur_robot_controllers::PayloadOperation::ADD);
    grasp_container->add(std::move(payload_stage));
  }

  graspObject(container,                    //
              solver,                       //
              "grasp " + to_object_name,    //
              planning_group_,              //
              planning_end_effector_,       //
              from_object_name,             //
              from_offset_object,           //
              to_object_name,               //
              to_offset_object,             //
              approach,                     //
              retreat,                      //
              allow_collision_names,        //
              attached_object_names,        //
              std::move(grasp_container),   //
              std::move(move_to_wrapper),   //
              std::move(approach_wrapper),  //
              std::move(retreat_wrapper));  //

  if (to_object->second->parent())
  {
    auto parent = to_object->second->parent();
    sodf::removeChildParentRelationship(to_object->second, parent);
  }
}

UngraspObjectFromGripper::UngraspObjectFromGripper(const std::string& planning_group,                              //
                                                   const std::string& planning_end_effector,                       //
                                                   const std::string& robot_base_link,                             //
                                                   const std::string& robot_eef_link,                              //
                                                   const std::string& cartesian_force_controller_name,             //
                                                   const JointPositionControllerID& joint_position_controller_id,  //
                                                   const FZICartesianForceControllerID& cartesian_force_controller_id,  //
                                                   const RobotiqSensorFT300ID& ft_sensor_id,          //
                                                   const RobotiqGripper2f140ID& gripper_id,           //
                                                   const CartesianFeedbackID& cartesian_feedback_id,  //
                                                   const MoveToSolutionID& move_to_solution_id,       //
                                                   const RobotSetPayloadID& set_payload_id)

  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , robot_base_link_(robot_base_link)
  , robot_eef_link_(robot_eef_link)
  , cartesian_force_controller_name_(cartesian_force_controller_name)
  , joint_position_controller_id_(joint_position_controller_id)
  , cartesian_force_controller_id_(cartesian_force_controller_id)
  , ft_sensor_id_(ft_sensor_id)
  , gripper_id_(gripper_id)
  , cartesian_feedback_id_(cartesian_feedback_id)
  , move_to_solution_id_(move_to_solution_id)
  , set_payload_id_(set_payload_id)
  , controller_feedback_topics_(fzi_cartesian_controllers::fillStateFeedbackTopics(cartesian_force_controller_name_))

{
}

void UngraspObjectFromGripper::setupInContact(moveit::task_constructor::ContainerBase& container,             //
                                              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                              sodf::ObjectMap& object_map,                                    //
                                              const std::string& from,                                        //
                                              const Eigen::Isometry3d& from_offset,                           //
                                              const std::string& to,                                          //
                                              const Eigen::Isometry3d& to_offset, double pre_approach_distance,
                                              double insert_distance, double pre_retreat_distance,
                                              double retreat_distance, double target_force,
                                              double error_scaling,  //
                                              double gap_size,       //
                                              double ungrasp_speed)  //

{
  // split object and element
  std::string from_object_name, from_element_name;
  sodf::splitObjectElement(from, from_object_name, from_element_name);

  std::string to_object_name, to_element_name;
  sodf::splitObjectElement(to, to_object_name, to_element_name);

  auto from_object = object_map.find(from_object_name);
  if (from_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + from_object_name);

  auto to_object = object_map.find(to_object_name);
  if (to_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + to_object_name);

  // Compute offset base on object map
  Eigen::Isometry3d from_element_offset = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  if (!from_element_name.empty())
    from_element_offset = from_object->second->displayInRootEigen(from_element_name);
  if (!to_element_name.empty())
    to_element_offset = to_object->second->displayInRootEigen(to_element_name);

  Eigen::Isometry3d from_object_offset = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d to_object_offset = Eigen::Isometry3d::Identity();

  from_object_offset = from_element_offset * from_offset;
  to_object_offset = to_element_offset * to_offset;

  // attach/allow/disalow collision
  NamePairs approach_allow_collision_names{ { to_object_name, from_object_name } };

  NamePairs detach_object_names;
  detach_object_names.emplace_back(from_object->second->id(), robot_eef_link_);

  // detach children
  for (const auto& child : from_object->second->children())
    detach_object_names.emplace_back(child->id(), from_object->second->parent()->id());

  NamePairs retreat_disallow_collision_names{ { to_object_name, from_object_name } };
  for (const auto& child : from_object->second->children())
    retreat_disallow_collision_names.emplace_back(child->id(), from_object->second->parent()->id());

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /**
   * Pre-Aprroach Wrapper
   */
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  pre_approach_wrapper->insertCallback(
      passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

  /**
   * Approach Wrapper
   */
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* approach_wrapper_ptr = approach_wrapper.get();

    auto parameters = ApplyWrenchParameters(ft_sensor_id_.send_command,                  //
                                            cartesian_feedback_id_.start,                //
                                            cartesian_force_controller_id_.start,        //
                                            cartesian_force_controller_id_.send_wrench,  //
                                            cartesian_feedback_id_.send_goal,            //
                                            cartesian_force_controller_name_,            //
                                            from_object_name,                            //
                                            robot_base_link_,                            //
                                            robot_eef_link_,                             //
                                            from_object_name,                            //
                                            from_object_offset,                          //
                                            from_object_offset);                         //

    // Target wrench
    parameters.controller_target_wrench.wrench.force.x = target_force;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.05;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Solver config
    parameters.controller_config.error_scale = error_scaling;
    parameters.controller_config.iterations = 5;
    parameters.controller_config.publish_state_feedback = true;

    // Wait until feedback is reached
    parameters.feedback_wrench_goal.topic_name = controller_feedback_topics_.sensor_wrench;
    parameters.feedback_wrench_goal.check_force_x = true;
    parameters.feedback_wrench_goal.goal.wrench.force.x =
        target_force - 1.5;  // Must be a little lower then the traget wrench

    applyWrench(approach_wrapper_ptr, parameters);

    stopWrench(approach_wrapper_ptr,                        //
               cartesian_force_controller_id_.stop,         //
               cartesian_force_controller_id_.send_wrench,  //
               cartesian_feedback_id_.stop);                //
  }

  /**
   * Release + CoM Update
   */
  auto release_container = std::make_unique<moveit::task_constructor::SerialContainer>();
  {
    auto release_object_stage =
        robotiq::gripper_2f140::moveToGap("Open", gripper_id_.send_command, gap_size, 0.0, ungrasp_speed, 0.0);
    // auto release_object_stage = robotiq::gripper_2f140::openGripper(gripper_id_.send_command, 0.03, 1.0);

    release_container->add(std::move(release_object_stage));

    // compute COG
    std::vector<geometry_msgs::InertiaStamped> inertias;

    for (const auto& pair : detach_object_names)
    {
      auto& object_id = pair.first;

      auto object = object_map.find(object_id);
      if (object == object_map.end())
        throw std::runtime_error("Cannot find atached object: " + object_id);

      inertias.emplace_back(object->second->inertia());
    }

    auto payload_stage = ur_robot_controllers::setPayload("update CoM", set_payload_id_.send_command, inertias,
                                                          ur_robot_controllers::PayloadOperation::SUBSTRACT);
    release_container->add(std::move(payload_stage));
  }

  /**
   * Pre-Retreat Stage sequence
   */
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    StageWrapper* pre_retreat_wrapper_ptr = pre_retreat_wrapper.get();

    auto parameters = ApplyWrenchParameters(ft_sensor_id_.send_command,                  //
                                            cartesian_feedback_id_.start,                //
                                            cartesian_force_controller_id_.start,        //
                                            cartesian_force_controller_id_.send_wrench,  //
                                            cartesian_feedback_id_.send_goal,            //
                                            cartesian_force_controller_name_,            //
                                            from_object_name,                            //
                                            robot_base_link_,                            //
                                            robot_eef_link_,                             //
                                            from_object_name,                            //
                                            from_object_offset,                          //
                                            from_object_offset);                         //

    // Target wrench
    parameters.controller_target_wrench.wrench.force.x = -target_force;

    // PID
    parameters.controller_spatial_pd_gains.trans_x.p = 0.05;
    parameters.controller_spatial_pd_gains.trans_y.p = 0.01;
    parameters.controller_spatial_pd_gains.trans_z.p = 0.01;
    parameters.controller_spatial_pd_gains.rot_x.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_y.p = 0.0001;
    parameters.controller_spatial_pd_gains.rot_z.p = 0.0001;

    // Solver config
    parameters.controller_config.error_scale = error_scaling;
    parameters.controller_config.iterations = 5;
    parameters.controller_config.publish_state_feedback = true;

    // Wait until feedback is reached
    parameters.feedback_relative_pose_goal.topic_name = controller_feedback_topics_.pose;
    parameters.feedback_relative_pose_goal.check_position_x = true;
    parameters.feedback_relative_pose_goal.goal.pose.position.x = -insert_distance;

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

    stopWrench(pre_retreat_wrapper_ptr,                     //
               cartesian_force_controller_id_.stop,         //
               cartesian_force_controller_id_.send_wrench,  //
               cartesian_feedback_id_.stop);                //

    /// Post end-trajectory Move to Joint Constraint
    {
      double max_distance = 0.5;

      auto callback = move_to_solution::moveToEndTrajectory(move_to_solution_id_.end_trajectory,  //
                                                            planning_group_,                      //
                                                            max_distance);                        //
      pre_retreat_wrapper->insertCallback(callback);
    }
  }

  /**
   * Retreat Wrapper
   */
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  insertReleaseObject(container,                         //
                      solver,                            //
                      "insert release object",           //
                      planning_group_,                   //
                      planning_end_effector_,            //
                      robot_eef_link_,                   //
                      from_object_name,                  //
                      from_object_offset,                //
                      to_object_name,                    //
                      to_object_offset,                  //
                      pre_approach_distance,             //
                      insert_distance,                   //
                      pre_retreat_distance,              //
                      retreat_distance,                  //
                      approach_allow_collision_names,    //
                      detach_object_names,               //
                      retreat_disallow_collision_names,  //
                      std::move(release_container),      //
                      std::move(move_to_wrapper),        //
                      std::move(pre_approach_wrapper),   //
                      std::move(approach_wrapper),       //
                      std::move(pre_retreat_wrapper),    //
                      std::move(retreat_wrapper));       //

  sodf::addChildParentRelationship(from_object->second, to_object->second);
}

void UngraspObjectFromGripper::setupNoContact(moveit::task_constructor::ContainerBase& container,             //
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
                                              double gap_size,                                                //
                                              double ungrasp_speed)                                           //
{
  // split object and element
  std::string from_object_name, from_element_name;
  sodf::splitObjectElement(from, from_object_name, from_element_name);

  std::string to_object_name, to_element_name;
  sodf::splitObjectElement(to, to_object_name, to_element_name);

  auto from_object = object_map.find(from_object_name);
  if (from_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + from_object_name);

  auto to_object = object_map.find(to_object_name);
  if (to_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + to_object_name);

  // Compute offset base on object map
  Eigen::Isometry3d from_element_offset = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d to_element_offset = Eigen::Isometry3d::Identity();

  if (!from_element_name.empty())
    from_element_offset = from_object->second->displayInRootEigen(from_element_name);
  if (!to_element_name.empty())
    to_element_offset = to_object->second->displayInRootEigen(to_element_name);

  Eigen::Isometry3d from_object_offset = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d to_object_offset = Eigen::Isometry3d::Identity();

  from_object_offset = from_element_offset * from_offset;
  to_object_offset = to_element_offset * to_offset;

  // attach/allow/disalow collision
  NamePairs approach_allow_collision_names{ { to_object_name, from_object_name } };

  NamePairs detach_object_names;
  detach_object_names.emplace_back(from_object->second->id(), robot_eef_link_);

  // detach children
  for (const auto& child : from_object->second->children())
    detach_object_names.emplace_back(child->id(), from_object->second->parent()->id());

  NamePairs retreat_disallow_collision_names{ { to_object_name, from_object_name } };
  for (const auto& child : from_object->second->children())
    retreat_disallow_collision_names.emplace_back(child->id(), from_object->second->parent()->id());

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /**
   * Pre-Aprroach Wrapper
   */
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /**
   * Approach Wrapper
   */
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /**
   * Release + CoM Update
   */
  auto release_container = std::make_unique<moveit::task_constructor::SerialContainer>();
  {
    // auto release_object_stage = robotiq::gripper_2f140::openGripper(gripper_id_.send_command, 0.03, 1.0);
    auto release_object_stage =
        robotiq::gripper_2f140::moveToGap("Open", gripper_id_.send_command, gap_size, 0.0, ungrasp_speed, 0.0);

    release_container->add(std::move(release_object_stage));

    // compute COG
    std::vector<geometry_msgs::InertiaStamped> inertias;

    for (const auto& pair : detach_object_names)
    {
      auto& object_id = pair.first;

      auto object = object_map.find(object_id);
      if (object == object_map.end())
        throw std::runtime_error("Cannot find atached object: " + object_id);

      inertias.emplace_back(object->second->inertia());
    }

    auto payload_stage = ur_robot_controllers::setPayload("update CoM", set_payload_id_.send_command, inertias,
                                                          ur_robot_controllers::PayloadOperation::SUBSTRACT);
    release_container->add(std::move(payload_stage));
  }

  /**
   * Pre-Retreat Stage sequence
   */
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  /**
   * Retreat Wrapper
   */
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  insertReleaseObject(container,                         //
                      solver,                            //
                      "insert release object",           //
                      planning_group_,                   //
                      planning_end_effector_,            //
                      robot_eef_link_,                   //
                      from_object_name,                  //
                      from_object_offset,                //
                      to_object_name,                    //
                      to_object_offset,                  //
                      pre_approach_distance,             //
                      insert_distance,                   //
                      pre_retreat_distance,              //
                      retreat_distance,                  //
                      approach_allow_collision_names,    //
                      detach_object_names,               //
                      retreat_disallow_collision_names,  //
                      std::move(release_container),      //
                      std::move(move_to_wrapper),        //
                      std::move(pre_approach_wrapper),   //
                      std::move(approach_wrapper),       //
                      std::move(pre_retreat_wrapper),    //
                      std::move(retreat_wrapper));       //

  sodf::addChildParentRelationship(from_object->second, to_object->second);
}

}  // namespace task_builder
}  // namespace mimik
