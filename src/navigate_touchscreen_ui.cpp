/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2021, Captain Yoshi
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Author: Captain Yoshi
   Desc: Grasp the Eppendrof PCR from the Biorad Thermal Cycler T100
*/

// ROS
#include <ros/ros.h>

// Robotiq
#include <robotiq_2f_gripper_control/conversion.h>

// MBS
#include <moveit_benchmark_suite/mtc/pickplace_builder.h>
#include <moveit_benchmark_suite/mtc/pickplace_profiler.h>
#include <moveit_benchmark_suite/tools/rviz_visualization.h>

#include <moveit_benchmark_suite/utils.h>

#include <control_msgs/Robotiq2fGripperCommandGoal.h>
#include <control_msgs/Robotiq2fGripperCommandAction.h>

#include <moveit_benchmark_suite/io.h>
#include <moveit_benchmark_suite/planning.h>

#include <mimik_task_space/mtc/robotiq/mtc_gripper_2f140.h>
#include <mimik_task_space/mtc/biorad/mtc_thermal_cycler_t100.h>
#include <mimik_task_space/mtc/grasp_object.h>

#include <mimik_task_space/mtc/controllers.h>

#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/noop.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";
constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";

int main(int argc, char** argv)
{
  ros::init(argc, argv, "navigate_touchscreen_ui");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // Get config
  std::string filename;
  bool simulation;
  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(SIMULATION_PARAMETER, simulation);

  // MTC task
  using namespace moveit::task_constructor;

  moveit::task_constructor::Stage* stage_forward_ptr_ = nullptr;

  // Construct Task
  // --------------
  Task t;
  t.stages()->setName("Alpha1-Protocol");

  t.loadRobotModel();
  t.setProperty("group", ARM_GROUP_NAME);
  t.setProperty("eef", "gripper");

  auto scene = std::make_shared<moveit_benchmark_suite::Scene>(t.getRobotModel());

  auto& state = scene->getCurrentState();

  // set valid start state for simulation
  std::map<std::string, double> positions = {
    { "ur3_elbow_joint", -1.382301 },    { "ur3_shoulder_lift_joint", -2.02 }, { "ur3_shoulder_pan_joint", -1.6468927 },
    { "ur3_wrist_1_joint", 5.34175471 }, { "ur3_wrist_2_joint", 1.0325368 },   { "ur3_wrist_3_joint", 5.45694644 }
  };

  for (const auto& position : positions)
    state.setJointPositions(position.first, &position.second);

  if (!scene->fromYAMLFile(filename))
    return -18;

  std::vector<moveit_msgs::CollisionObject> lids;
  lids.emplace_back();
  lids.emplace_back();
  lids.emplace_back();

  scene->getScene()->getCollisionObjectMsg(lids[0], "thermal_cycler_lid_closed");
  scene->getScene()->getCollisionObjectMsg(lids[1], "thermal_cycler_lid1_open");
  scene->getScene()->getCollisionObjectMsg(lids[2], "thermal_cycler_lid2_open");

  scene->removeCollisionObject("thermal_cycler_lid_closed");
  scene->removeCollisionObject("thermal_cycler_lid1_open");

  auto cartesian_interpolation = std::make_shared<solvers::CartesianPath>();

  if (simulation)
  {
    // Fixed state
    {
      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(scene->getScene());
      stage_forward_ptr_ = fixed_state.get();  // Forward current_state on to grasp pose generator

      t.add(std::move(fixed_state));
    }
  }

  else
  {
    // Current State
    {
      auto current_state = std::make_unique<stages::CurrentState>("current state");

      t.add(std::move(current_state));
    }

    {  // Add collision objects
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Add World");

      std::vector<moveit_msgs::CollisionObject> collision_objs;
      scene->getScene()->getCollisionObjectMsgs(collision_objs);

      for (const auto& obj : collision_objs)
        stage->addObject(obj);

      t.add(std::move(stage));
    }
  }

  // Construct MTC Task
  // ------------------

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

  moveit::task_constructor::Stage* monitoring_stage_ptr;

  double pre_gap_size = 0.05;

  mtc::robotiq::gripper_2f140::moveToGap(*t.stages(), monitoring_stage_ptr,
                                         "gripper MoveToGap" + std::to_string(pre_gap_size),
                                         mtc::GRIPPER_CONTROLLER_NAME, pre_gap_size, 0.0, 0.25, 1.0);

  {  // Move-to pre-grasp
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    stage->setProperty("controller_name", mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);

    t.add(std::move(stage));
  }

  std::string object_name = "stylus/head/top";
  // std::string object_grasp_link = "pcr/parallel_planes_center";
  std::string object_grasp_link = "robotiq_2f140_tcp";
  // Eigen::Isometry3d object_grasp_offset;

  tf2::Quaternion quat;

  // tf2::toMsg<typename A, typename B>(const A &a)

  quat.setRPY(M_PI / 2, -M_PI / 2, M_PI);
  std::cout << "x = " << quat.getX() << std::endl;
  std::cout << "y = " << quat.getY() << std::endl;
  std::cout << "z = " << quat.getZ() << std::endl;
  std::cout << "w = " << quat.getW() << std::endl;

  Eigen::Quaterniond q;

  // ROS convention: Fixed axis roll, pitch, yaw about X, Y, Z axes respectively
  // q = Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
  //     Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX());
  q = Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ());

  std::cout << "x = " << q.x() << std::endl;
  std::cout << "y = " << q.y() << std::endl;
  std::cout << "z = " << q.z() << std::endl;
  std::cout << "w = " << q.w() << std::endl;

  double gap_size = 0.03;
  double tcp_frame_offset = Robotiq2f140::compute_tcp_frame_offset(gap_size);  // eef -x axis

  std::cout << "tcp frame offset = " << tcp_frame_offset << std::endl;

  Eigen::Isometry3d object_grasp_offset = Eigen::Isometry3d(q);

  object_grasp_offset.translation() = Eigen::Vector3d((0.02 + tcp_frame_offset), 0, 0);  // wrt. the object frame

  object_grasp_offset = object_grasp_offset.inverse();

  std::string attached_object_name = "stylus";
  std::set<std::string> attached_object_names{

    attached_object_name
  };

  std::vector<std::pair<std::string, std::string>> allow_collision_names{

    { "robotiq_2f140_right_fingertip_pad", attached_object_name },
    { "robotiq_2f140_left_fingertip_pad", attached_object_name },
  };

  mtc::graspObject(t, "grasp_object", object_name, object_grasp_link, object_grasp_offset, pre_gap_size, gap_size,
                   monitoring_stage_ptr, 2 * M_PI / 4, allow_collision_names, attached_object_names,
                   mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);

  {
    auto stage = std::make_unique<stages::NoOp>("monitoring stage");

    monitoring_stage_ptr = stage.get();

    t.add(std::move(stage));
  }

  {  // Move-to pre-grasp
    auto stage = std::make_unique<stages::Connect>(
        "move to touchscreen", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    stage->setProperty("controller_name", mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);

    t.add(std::move(stage));
  }

  // Generate Insertion Pose
  // -------------------
  {
    // Sample grasp pose
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateInsertionPose>("generate insertion pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setObject("thermal_cycler/touchscreen");
    stage->setObjectOffset([] {
      geometry_msgs::Pose pose;
      pose.position.x = -0.02;
      Eigen::Isometry3d offset;
      return pose;
    }());

    stage->setAngleDelta(2 * M_PI / 8.0);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("grasp pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);

    // Eigen::Isometry3d pose;
    // pose.translation() = Eigen::Vector3d(0, 0, -0.00585);

    wrapper->setIKFrame("stylus/tip/insert/into");

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });
    t.add(std::move(wrapper));
  }

  // Move to screen center
  double touchscreen_y_rel_offset = 0;
  double touchscreen_z_rel_offset = 0;

  // Move Relative to Incubate
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("MoveRel Pre Incubate button",
                                                                                  pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = 0;
    direction.vector.y = -0.01425 - touchscreen_y_rel_offset;
    direction.vector.z = -0.0026 - touchscreen_z_rel_offset;

    touchscreen_y_rel_offset = direction.vector.y;
    touchscreen_z_rel_offset = direction.vector.z;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Allow collision: stylus with thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermal_cycler)");
    stage->allowCollisions("stylus", "thermal_cycler", true);

    t.add(std::move(stage));
  }

  // Push Incubate Btn
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Push Incubate Btn", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = 0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Push Run Retreat
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Retreat Incubate Btn", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = -0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Allow collision: stylus with thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermal_cycler)");
    stage->allowCollisions("stylus", "thermal_cycler", false);

    t.add(std::move(stage));
  }

  // Incubate Run Btn
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("MoveRel Pre Run Btn", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = 0;
    direction.vector.y = -0.04675 - touchscreen_y_rel_offset;
    direction.vector.z = -0.0379 - touchscreen_z_rel_offset;

    touchscreen_y_rel_offset = direction.vector.y;
    touchscreen_z_rel_offset = direction.vector.z;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Allow collision: stylus with thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermal_cycler)");
    stage->allowCollisions("stylus", "thermal_cycler", true);

    t.add(std::move(stage));
  }

  // Push Run Btn
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Push Run Btn", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = 0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Push Run Retreat
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Retreat Run Btn", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermal_cycler/touchscreen";
    direction.vector.x = -0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  // Allow collision: stylus with thermal_cycler
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermal_cycler)");
    stage->allowCollisions("stylus", "thermal_cycler", false);

    t.add(std::move(stage));
  }

  // Goto Incubate Screen State and press Run button

  // enum class Color { red, green = 20, blue };

  // struct StateButtons{
  //   std::string name;

  //   std::vector<> button

  // };

  // Populate Stage ID
  // -----------------
  t.compute_stage_id();

  // Plan
  // ----
  try
  {
    if (!t.plan(5))
    {
      ROS_WARN("Plan failed");

      ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
      ros::waitForShutdown();
      return 0;
    }
  }
  catch (moveit::task_constructor::InitStageException e)
  {
    ROS_ERROR_STREAM(e);

    ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
    ros::waitForShutdown();
    return 0;
  }

  if (simulation)
  {
    // Execute in simulation
    ROS_INFO("Executing solution trajectory (Press ENTER)");
    moveit_benchmark_suite::waitForKeyPress();

    moveit_msgs::MoveItErrorCodes execute_result;

    execute_result = t.execute(*t.solutions().back());

    if (execute_result.val != moveit_msgs::MoveItErrorCodes::SUCCESS)
      ROS_ERROR_STREAM("Task execution failed and returned: " << execute_result.val);

    ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
    ros::waitForShutdown();
    return 0;
  }

  ROS_INFO("Prepare Best Solution (Press ENTER)");
  moveit_benchmark_suite::waitForKeyPress();

  // Convert solution to controller sequence
  // ---------------------------------------
  std::vector<mtc::ControllerVariant> controller_variants;
  if (!mtc::fill_controller_parameters(t, controller_variants))
    return 0;

  // Run Controllers
  // ---------------
  execute_task(nh, controller_variants);

  ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}
