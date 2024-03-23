#include <mimik_task_space/mtc/biorad/mtc_thermal_cycler_t100.h>
#include <mimik_task_space/mtc/property_names.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/generate_pose.h>

#include <moveit/task_constructor/solvers/pipeline_planner.h>

namespace mtc {
namespace biorad {
namespace thermal_cycler_t100 {

constexpr char ARM_GROUP_NAME[] = "eef_gripper";
constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";

constexpr char GRIPPER_EEF_LINK[] = "robotiq_2f140_tcp";

constexpr char LID_CLOSED_MESH_RESOURCE[] = "package://mimik_description/meshes/biorad/thermal_cycler_t100/collision/"
                                            "lid_closed_620.stl";
constexpr char LID_OPEN1_MESH_RESOURCE[] = "package://mimik_description/meshes/biorad/thermal_cycler_t100/"
                                           "collision/lid1_open_1k.stl";
constexpr char LID_OPEN2_MESH_RESOURCE[] = "package://mimik_description/meshes/biorad/thermal_cycler_t100/"
                                           "collision/lid2_open_1k.stl";

void openLid(moveit::task_constructor::Task& task, const std::string& collision_object_name,
             const std::vector<moveit_msgs::CollisionObject>& lids, const std::string& controller_id)
{
  if (lids.size() != 3)
    throw std::runtime_error("Needs 3 Collision Objects representing different states of the thermal cycler lid");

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

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("Approach Pre-Open", pilz_planner_ptp);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setGoal(goal);
    // stage->setPathConstraints(path_constraints);

    open->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (newport_base, thermal_cycler)");
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_left_fingertip_pad", true);

    stage->allowCollisions("thermal_cycler_lid_closed", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid_closed", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermal_cycler_lid_closed", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid_closed", "robotiq_2f140_left_fingertip_pad", true);

    open->add(std::move(stage));
  }

  // Move to Pre-Open 1st Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open (x + 0.06) wrt. the " + collision_object_name, pilz_planner_lin);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
        "allow collision (newport_base, thermal_cycler)");
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_right_fingertip", false);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_right_fingertip_pad", false);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_left_fingertip", false);
    stage->allowCollisions("thermal_cycler", "robotiq_2f140_left_fingertip_pad", false);

    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_left_fingertip_pad", true);

    open->add(std::move(stage));
  }

  // Move to Pre-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Open2 (x + 0.045) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setGoal(goal);
    stage->setPathConstraints(path_constraints);

    open->add(std::move(stage));
  }

  // Move to Post-Open2
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Post-Open2 (z + 0.03) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    throw std::runtime_error("Needs 3 Collision Objects representing different states of the thermal cycler lid");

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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = GRIPPER_EEF_LINK;
    direction.vector.x = 0.04;

    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  // Allow collision: fingert_tip -> thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (thermal_cycler_lid2_open, gripper fingertips)");

    stage->allowCollisions("thermal_cycler_lid2_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid2_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermal_cycler_lid2_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid2_open", "robotiq_2f140_left_fingertip_pad", true);

    close->add(std::move(stage));
  }

  // Close 2nd Lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Close 2nd Lid (x - 0.3133) wrt. the " + collision_object_name, pilz_planner_lin);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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

  // {
  //   geometry_msgs::PoseStamped goal;
  //   goal.header.frame_id = collision_object_name;
  //   // robotiq_2f140_tcp wrt. the cad (no calibration)
  //   // goal.pose.position.x = 0.0067;
  //   // goal.pose.position.y = 0.0;
  //   // goal.pose.position.z = 0.3226;
  //   // goal.pose.orientation.x = 0.7071549058331522;
  //   // goal.pose.orientation.y = -6.780490143137863e-05;
  //   // goal.pose.orientation.z = -0.7070586442641341;
  //   // goal.pose.orientation.w = -9.016632817826499e-05;

  //   // robotiq_2f140_tcp wrt. the calibration
  //   goal.pose.position.x = 0.008855315828432;
  //   goal.pose.position.y = 0.0;
  //   goal.pose.position.z = 0.320995100917415;
  //   goal.pose.orientation.x = 0.7071549058331522;
  //   goal.pose.orientation.y = -6.780490143137863e-05;
  //   goal.pose.orientation.z = -0.7070586442641341;
  //   goal.pose.orientation.w = -9.016632817826499e-05;

  //   auto stage =
  //       std::make_unique<moveit::task_constructor::stages::MoveTo>("MoveTo Pre-Close 1st Lid", pilz_planner_ptp);
  //   stage->setProperty(CONTROLLER_ID_PROPERTY, controller_id);
  //   stage->setGroup(ARM_GROUP_NAME);
  //   stage->setGoal(goal);

  //   close->add(std::move(stage));
  // }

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
        "allow collision (thermal_cycler_lid1_open, robotiq fingertips)");
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_right_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_right_fingertip_pad", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_left_fingertip", true);
    stage->allowCollisions("thermal_cycler_lid1_open", "robotiq_2f140_left_fingertip_pad", true);

    close->add(std::move(stage));
  }

  // Move to Pre-Close Mid 1st lid
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>(
        "Pre-Close Mid 1st Lid (x - 0.028, z - 0.030) wrt. " + collision_object_name, pilz_planner_lin);
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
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
    stage->setProperty(mtc::property_name::CONTROLLER_ID_NAME, controller_id);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = collision_object_name;
    direction.vector.z = 0.09;
    stage->setDirection(direction);

    close->add(std::move(stage));
  }

  task.add(std::move(close));
}

}  // namespace thermal_cycler_t100
}  // namespace biorad
}  // namespace mtc
