#include <oscar/task_builder/tool/biorad_thermocycler_t100.h>
#include <oscar/task_builder/property_names.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/generate_pose.h>

#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <oscar/task_builder/robot/passthrough_controllers.h>

#include <sodf/elements/mesh.h>

#include <oscar/task_builder/tool/robotiq_gripper_2f140.h>
#include <oscar/task_builder/sodf/sodf_to_moveit.h>

namespace oscar {
namespace task_builder {
namespace biorad {
namespace thermocycler_t100 {

constexpr char ARM_GROUP_NAME[] = "eef_gripper";
constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";

constexpr char GRIPPER_EEF_LINK[] = "robotiq_2f140_tcp";

constexpr char LID_CLOSED_MESH_RESOURCE[] = "package://oscar_description/meshes/biorad/thermocycler_t100/collision/"
                                            "lid_closed_620.stl";
constexpr char LID_OPEN1_MESH_RESOURCE[] = "package://oscar_description/meshes/biorad/thermocycler_t100/"
                                           "collision/lid1_open_1k.stl";
constexpr char LID_OPEN2_MESH_RESOURCE[] = "package://oscar_description/meshes/biorad/thermocycler_t100/"
                                           "collision/lid2_open_1k.stl";

void openLid(moveit::task_constructor::ContainerBase& container, const std::string& planning_group,
             const std::string& robot_eef_link, moveit::task_constructor::solvers::PlannerInterfacePtr solver_lin,
             moveit::task_constructor::solvers::PlannerInterfacePtr solver_circ,
             const JointPositionControllerID& joint_position_id, const RobotiqGripper2f140ID& gripper_id,
             sodf::ObjectMap& object_map, sodf::ObjectID object_id)
{
  // find object
  auto object_it = object_map.find(object_id);
  if (object_it == object_map.end())
    throw std::runtime_error("Cannot find object: " + object_id);

  auto& object = object_it->second;

  // Close gripper
  {
    robotiq::gripper_2f140::closeGripper(container, gripper_id.send_command, 0.25, 1.0);
  }

  // Open Lid as a sequence
  auto open = std::make_unique<moveit::task_constructor::SerialContainer>("open lid task");

  // Move to Approach Pre-Open 1st Lid
  {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = object_id;

    // robotiq_2f140_tcp wrt. the calibratation
    goal.pose.position.x = -0.09558;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.2;
    goal.pose.orientation.x = 0.6830775088585139;
    goal.pose.orientation.y = 0.18297246393824848;
    goal.pose.orientation.z = -0.18301542640870094;
    goal.pose.orientation.w = 0.6829579401606336;

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Approach Pre-Open", solver_lin);
    stage->setGroup(planning_group);
    stage->setGoal(goal);
    stage->setIKFrame(robot_eef_link);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermocycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (thermocycler, gripper fingers)");
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip_pad", true);

    open->add(std::move(stage));
  }

  // Move to Pre-Open 1st Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open (x + 0.06) wrt. the " + object_id, solver_lin);

    stage->setGroup(planning_group);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = 0.06;

    stage->setDirection(direction);
    stage->setIKFrame(robot_eef_link);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // Move to Open1
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Open 1st Lid (z + 0.1) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.z = 0.1;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // PlanningScene -> Open Handle
  {
    std::string joint_element = "joint/handle";
    std::string joint_position = "open";

    if (!object->updateJointPosition(joint_element, joint_position))
      throw std::runtime_error("Failed to update joint " + joint_element + " with position " + joint_position);

    std::vector<moveit_msgs::CollisionObject> collision_objects;
    if (!sodfToMoveit(object, object_map, collision_objects, false) || collision_objects.size() != 1)
      throw std::runtime_error("Failed to compute mesh poses");

    collision_objects[0].operation = moveit_msgs::CollisionObject::MOVE;

    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Move Mesh: " + object_id);

    stage->moveObject(collision_objects[0]);
    open->add(std::move(stage));
  }

  // Move to Pre-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open2 (x + 0.045) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = 0.045;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // Open 2nd Lid
  {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = object_id;
    goal.pose.position.x = 0.2821;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.369;
    goal.pose.orientation.x = 0.6830775088585139;
    goal.pose.orientation.y = 0.18297246393824848;
    goal.pose.orientation.z = -0.18301542640870094;
    goal.pose.orientation.w = 0.6829579401606336;

    // position of the center point
    moveit_msgs::Constraints path_constraints;
    path_constraints.name = "center";
    path_constraints.position_constraints.emplace_back();

    auto& pc = path_constraints.position_constraints.front();
    pc.header.frame_id = object_id;
    pc.link_name = robot_eef_link;
    pc.weight = 1.0;
    pc.constraint_region.primitive_poses.emplace_back();
    pc.constraint_region.primitive_poses.front().position.x = 0.172;
    pc.constraint_region.primitive_poses.front().position.y = 0.0;
    pc.constraint_region.primitive_poses.front().position.z = 0.2263;

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Open 2nd Lid (CIRC)", solver_circ);
    stage->setGroup(planning_group);
    stage->setGoal(goal);
    stage->setPathConstraints(path_constraints);
    stage->setIKFrame(robot_eef_link);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // Move to Post-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Post-Open2 (z + 0.03) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    // direction.vector.z = 0.03;
    direction.vector.z = 0.07;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // PlanningScene -> Open Lid
  {
    std::string joint_element = "joint/lid";
    std::string joint_position = "open";

    if (!object->updateJointPosition(joint_element, joint_position))
      throw std::runtime_error("Failed to update joint " + joint_element + " with position " + joint_position);

    moveit_msgs::CollisionObject co;
    co.id = object_id;

    if (object->meshes().empty())
      throw std::runtime_error("Expected meshes in object: " + object_id);

    std::vector<moveit_msgs::CollisionObject> collision_objects;
    if (!sodfToMoveit(object, object_map, collision_objects, false) || collision_objects.size() != 1)
      throw std::runtime_error("Failed to compute mesh poses");

    collision_objects[0].operation = moveit_msgs::CollisionObject::MOVE;

    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Move Mesh: " + object_id);

    stage->moveObject(collision_objects[0]);
    open->add(std::move(stage));
  }

  // Disallow collision: fingert_tip -> thermocycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "disallow collision (thermocycler, gripper)");
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip", false);
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip_pad", false);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip", false);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip_pad", false);

    open->add(std::move(stage));
  }

  // Move to Post-Open2
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move to center" + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = -0.14;
    direction.vector.z = -0.05;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  // Move to Post-Open2
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move to center" + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = -0.2;
    direction.vector.z = -0.1;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    open->add(std::move(stage));
  }

  container.add(std::move(open));
}

void closeLid(moveit::task_constructor::ContainerBase& container, const std::string& planning_group,
              const std::string& planning_eef, const std::string& robot_eef_link,
              moveit::task_constructor::solvers::PlannerInterfacePtr solver_lin,
              const JointPositionControllerID& joint_position_id, const RobotiqGripper2f140ID& gripper_id,
              sodf::ObjectMap& object_map, sodf::ObjectID object_id)
{
  // find object
  auto object_it = object_map.find(object_id);
  if (object_it == object_map.end())
    throw std::runtime_error("Cannot find object: " + object_id);

  auto& object = object_it->second;

  // Close gripper
  {
    robotiq::gripper_2f140::closeGripper(container, gripper_id.send_command, 0.25, 1.0);
  }

  // Close Lid as a sequence
  auto close = std::make_unique<moveit::task_constructor::SerialContainer>("close lid task");
  close->setProperty("eef", planning_eef);
  close->setProperty("group", planning_group);

  // Move to Approach Pre-Close
  {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = object_id;

    goal.pose.position.x = -0.03609571304;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.3973649;
    goal.pose.orientation.x = 0.8521443828650116;
    goal.pose.orientation.y = 0.0010345749816142449;
    goal.pose.orientation.z = -0.523298247472117;
    goal.pose.orientation.w = 0.0027972484387657768;

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Approach Pre-Open", solver_lin);
    stage->setGroup(planning_group);
    stage->setGoal(goal);
    stage->setIKFrame(robot_eef_link);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // MoveRelative to Approach2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Approach2 Pre-Close 2nd Lid (x + 0.34066) wrt. the " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = 0.34066;

    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // MoveRelative to Approach3
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Approach3 Pre-Close 2nd Lid (x + 0.04) wrt. the " + std::string(GRIPPER_EEF_LINK), solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = GRIPPER_EEF_LINK;
    direction.vector.x = 0.04;

    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermocycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (thermocycler, gripper fingers)");
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions(object_id, "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions(object_id, "robotiq_2f140_left_fingertip_pad", true);

    close->add(std::move(stage));
  }

  // Close 2nd Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Close 2nd Lid (x - 0.3133) wrt. the " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = -0.3133;

    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // Move to Pre-Close 1st Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("rz +45°", solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = object_id;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 0.4693874772014;
    twist.twist.angular.z = 0;
    stage->setDirection(twist);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // Move to Pre-Close Mid 1st lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Close Mid 1st Lid (x - 0.028, z - 0.030) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.z = -0.0407;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // PlanningScene -> Close Lid
  {
    std::string joint_element = "joint/lid";
    std::string joint_position = "close";

    if (!object->updateJointPosition(joint_element, joint_position))
      throw std::runtime_error("Failed to update joint " + joint_element + " with position " + joint_position);

    std::vector<moveit_msgs::CollisionObject> collision_objects;
    if (!sodfToMoveit(object, object_map, collision_objects, false) || collision_objects.size() != 1)
      throw std::runtime_error("Failed to compute mesh poses");

    collision_objects[0].operation = moveit_msgs::CollisionObject::MOVE;

    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Move Mesh: " + object_id);

    stage->moveObject(collision_objects[0]);
    close->add(std::move(stage));
  }

  // Move to Pre - Close Mid 1st lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Close Mid 1st Lid (x - 0.028, z - 0.030) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.x = -0.028;
    direction.vector.z = -0.027;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // PlanningScene -> Close Handle
  {
    std::string joint_element = "joint/handle";
    std::string joint_position = "close";

    if (!object->updateJointPosition(joint_element, joint_position))
      throw std::runtime_error("Failed to update joint " + joint_element + " with position " + joint_position);

    std::vector<moveit_msgs::CollisionObject> collision_objects;
    if (!sodfToMoveit(object, object_map, collision_objects, false) || collision_objects.size() != 1)
      throw std::runtime_error("Failed to compute mesh poses");

    collision_objects[0].operation = moveit_msgs::CollisionObject::MOVE;

    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Move Mesh: " + object_id);

    stage->moveObject(collision_objects[0]);
    close->add(std::move(stage));
  }

  // Close 2nd Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Close 2nd Lid (z - 0.06685) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.z = -0.06685;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  // Retreat
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Retreat Up (z + 0.09) wrt. " + object_id, solver_lin);
    stage->setGroup(planning_group);
    stage->setIKFrame(robot_eef_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = object_id;
    direction.vector.z = 0.09;
    stage->setDirection(direction);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    close->add(std::move(stage));
  }

  container.add(std::move(close));
}

void openLid(moveit::task_constructor::Task& task, const std::string& collision_object_name,
             const std::vector<moveit_msgs::CollisionObject>& lids, const std::string& controller_id)
{
  if (lids.size() != 3)
    throw std::runtime_error("Needs 3 Collision Objects representing different states of the thermocycler lid");

  // TODO check that the gripper is closed

  // Prepare the planners
  // auto pilz_planner_ptp =
  //     std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  // pilz_planner_ptp->setPlannerId("PTP");
  // pilz_planner_ptp->setProperty("max_velocity_scaling_factor", 0.1);
  // pilz_planner_ptp->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_circ =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

  // Open Lid as a sequence
  auto open = std::make_unique<moveit::task_constructor::SerialContainer>("open lid task");

  // Move to Approach Pre-Open 1st Lid
  {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = collision_object_name;

    // robotiq_2f140_tcp wrt. the cad (no calibration)
    // goal.pose.position.x = -0.09748;
    // goal.pose.position.y = 0.0;
    // goal.pose.position.z = 0.2;
    // goal.pose.orientation.x = 0.6830775088585139;
    // goal.pose.orientation.y = 0.18297246393824848;
    // goal.pose.orientation.z = -0.18301542640870094;
    // goal.pose.orientation.w = 0.6829579401606336;

    // robotiq_2f140_tcp wrt. the calibratation
    goal.pose.position.x = -0.09558;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.2;
    goal.pose.orientation.x = 0.6830775088585139;
    goal.pose.orientation.y = 0.18297246393824848;
    goal.pose.orientation.z = -0.18301542640870094;
    goal.pose.orientation.w = 0.6829579401606336;

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Approach Pre-Open", pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setGoal(goal);
    // stage->setPathConstraints(path_constraints);

    open->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermocycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (newport_base, thermocycler)");
    stage->allowCollisions("thermocycler", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermocycler", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermocycler", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermocycler", "robotiq_2f140_left_fingertip_pad", true);

    stage->allowCollisions("thermocycler_lid_closed", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermocycler_lid_closed", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermocycler_lid_closed", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermocycler_lid_closed", "robotiq_2f140_left_fingertip_pad", true);

    open->add(std::move(stage));
  }

  // Move to Pre-Open 1st Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open (x + 0.06) wrt. the " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.x = 0.06;

    stage->setDirection(direction);

    open->add(std::move(stage));
  }

  // Move to Open1
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Open 1st Lid (z + 0.1) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.z = 0.1;
    stage->setDirection(direction);

    open->add(std::move(stage));
  }

  // Planning Scene Lid: Closed -> Open1
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Update Mesh: Lid -> Open1");

    stage->removeObject(lids[0].id);

    auto lid_open1 = lids[1];
    lid_open1.operation = lid_open1.ADD;

    stage->addObject(lid_open1);

    open->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> lid1_open
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (newport_base, thermocycler)");
    stage->allowCollisions("thermocycler", "robotiq_2f140_right_fingertip", false);
    stage->allowCollisions("thermocycler", "robotiq_2f140_right_fingertip_pad", false);
    stage->allowCollisions("thermocycler", "robotiq_2f140_left_fingertip", false);
    stage->allowCollisions("thermocycler", "robotiq_2f140_left_fingertip_pad", false);

    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_left_fingertip_pad", true);

    open->add(std::move(stage));
  }

  // Move to Pre-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open2 (x + 0.045) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.x = 0.045;
    stage->setDirection(direction);

    open->add(std::move(stage));
  }

  // Open 2nd Lid
  {
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = collision_object_name;
    goal.pose.position.x = 0.2821;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.369;
    goal.pose.orientation.x = 0.6830775088585139;
    goal.pose.orientation.y = 0.18297246393824848;
    goal.pose.orientation.z = -0.18301542640870094;
    goal.pose.orientation.w = 0.6829579401606336;

    // position of the center point
    moveit_msgs::Constraints path_constraints;
    path_constraints.name = "center";
    path_constraints.position_constraints.emplace_back();

    auto& pc = path_constraints.position_constraints.front();
    pc.header.frame_id = collision_object_name;
    pc.link_name = GRIPPER_EEF_LINK;
    pc.weight = 1.0;
    pc.constraint_region.primitive_poses.emplace_back();
    pc.constraint_region.primitive_poses.front().position.x = 0.172;
    pc.constraint_region.primitive_poses.front().position.y = 0.0;
    pc.constraint_region.primitive_poses.front().position.z = 0.2263;

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Open 2nd Lid (CIRC)", pilz_planner_circ);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setGoal(goal);
    stage->setPathConstraints(path_constraints);

    open->add(std::move(stage));
  }

  // Move to Post-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Post-Open2 (z + 0.03) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    // direction.vector.z = 0.03;
    direction.vector.z = 0.07;
    stage->setDirection(direction);

    open->add(std::move(stage));
  }

  // Planning Scene Lid: Open1 -> Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Update Mesh: Lid -> Open2");

    stage->removeObject(lids[1].id);

    auto lid_open2 = lids[2];
    lid_open2.operation = lid_open2.ADD;

    stage->addObject(lid_open2);

    open->add(std::move(stage));
  }

  task.add(std::move(open));
}

void closeLid(moveit::task_constructor::Task& task, moveit::task_constructor::Stage* initial_state_ptr,
              const std::string& collision_object_name, const std::vector<moveit_msgs::CollisionObject>& lids,
              const std::string& controller_id)
{
  if (lids.size() != 3)
    throw std::runtime_error("Needs 3 Collision Objects representing different states of the thermocycler lid");

  // TODO check that the gripper is closed

  // Prepare the planners
  auto pilz_planner_ptp =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_ptp->setPlannerId("PTP");
  pilz_planner_ptp->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_ptp->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_circ =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

  // Close Lid as a sequence
  auto close = std::make_unique<moveit::task_constructor::SerialContainer>("close lid task");
  close->setProperty("eef", "gripper");
  close->setProperty("group", ARM_GROUP_NAME);

  {
    // Sample poses
    auto stage = std::make_unique<moveit::task_constructor::stages::GeneratePose>("Generate Pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = collision_object_name;
    // robotiq_2f140_tcp wrt. the calibration
    goal.pose.position.x = -0.03609571304;
    goal.pose.position.y = 0.0;
    goal.pose.position.z = 0.3973649;
    goal.pose.orientation.x = 0.8521443828650116;
    goal.pose.orientation.y = 0.0010345749816142449;
    goal.pose.orientation.z = -0.523298247472117;
    goal.pose.orientation.w = 0.0027972484387657768;

    stage->setPose(goal);

    stage->setMonitoredStage(initial_state_ptr);  // hook into successful initial-phase solutions

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("Pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);
    wrapper->setTimeout(1);
    wrapper->setIKFrame(GRIPPER_EEF_LINK);

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });

    close->insert(std::move(wrapper));
  }

  // MoveRelative to Approach2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Approach2 Pre-Close 2nd Lid (x + 0.34066) wrt. the " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.x = 0.34066;

    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // MoveRelative to Approach3
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Approach3 Pre-Close 2nd Lid (x + 0.04) wrt. the " + std::string(GRIPPER_EEF_LINK), pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = GRIPPER_EEF_LINK;
    direction.vector.x = 0.04;

    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermocycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (thermocycler_lid2_open, gripper fingertips)");

    stage->allowCollisions("thermocycler_lid2_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermocycler_lid2_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermocycler_lid2_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermocycler_lid2_open", "robotiq_2f140_left_fingertip_pad", true);

    close->add(std::move(stage));
  }

  // Close 2nd Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Close 2nd Lid (x - 0.3133) wrt. the " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.x = -0.3133;

    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Move to Pre-Close 1st Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("rz +45°", pilz_planner_lin);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = collision_object_name;
    // twist.twist.angular.x = 0.0129333;
    // twist.twist.angular.y = -0.4693875;
    // twist.twist.angular.z = 0.0103703;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 0.4693874772014;
    twist.twist.angular.z = 0;
    stage->setDirection(twist);
    close->add(std::move(stage));
  }

  // Move to Pre-Close Mid 1st lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Close Mid 1st Lid (x - 0.028, z - 0.030) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.z = -0.0407;
    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Planning Scene Lid: Open2 -> Open1
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Update Mesh: Lid -> Open1");

    stage->removeObject(lids[2].id);

    auto lid_open1 = lids[1];
    lid_open1.operation = lid_open1.ADD;

    stage->addObject(lid_open1);

    close->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> lid1_open
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (thermocycler_lid1_open, robotiq fingertips)");
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermocycler_lid1_open", "robotiq_2f140_left_fingertip_pad", true);

    close->add(std::move(stage));
  }

  // Move to Pre - Close Mid 1st lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Close Mid 1st Lid (x - 0.028, z - 0.030) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.x = -0.028;
    direction.vector.z = -0.027;
    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Planning Scene Lid: Open1 -> Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Update Mesh: Lid -> Open2");

    stage->removeObject(lids[1].id);

    auto lid_closed = lids[0];
    lid_closed.operation = lid_closed.ADD;

    stage->addObject(lid_closed);

    close->add(std::move(stage));
  }

  // Close 2nd Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Close 2nd Lid (z - 0.06685) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    // direction.vector.z = 0.03;
    direction.vector.z = -0.06685;
    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Retreat
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Retreat Up (z + 0.09) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(property_name::CONTROLLER_ID, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.z = 0.09;
    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  task.add(std::move(close));
}

}  // namespace thermocycler_t100
}  // namespace biorad
}  // namespace task_builder
}  // namespace oscar
