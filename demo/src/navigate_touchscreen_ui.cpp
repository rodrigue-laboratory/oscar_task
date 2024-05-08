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
   Desc: Grasp the Eppendrof PCR from the Biorad Thermocycler T100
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

#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/noop.h>

#include <mimik/task_builder/tool/robotiq_gripper_2f140.h>
#include <mimik/task_builder/tool/biorad_thermocycler_t100.h>
#include <mimik/task_builder/primitive/grasp_object.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/property_names.h>

#include <mimik/task_execution/task_manager.h>
#include <mimik/task_execution/robot/mtc_execute_task_solution.h>
#include <mimik/task_execution/tool/robotiq_gripper_2f140.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";

// Controllers
constexpr char CTRL_NAME_ROBOT_JOINT_POSITION[] = "pos_joint_traj_controller";

// Action client
constexpr char MTC_ACTION_SERVER_NAME[] = "execute_task_solution";
constexpr char GRIPPER_ACTION_SERVER_NAME[] = "/robotiq/gripper";

// Controller ID's
constexpr char CTRL_ID_ROBOT_JOINT_POSITION[] = "robot joint position controller";
constexpr char CTRL_ID_GRIPPER[] = "gripper controller";

/**
 * Execute task on a real robot
 */
void executeTask(moveit::task_constructor::Task& task)
{
  using namespace mimik::task_execution;
  // Create controllers
  auto joint_position_controller =
      std::make_shared<MtcExecuteTaskSolution>(CTRL_NAME_ROBOT_JOINT_POSITION, MTC_ACTION_SERVER_NAME);
  auto gripper_controller = std::make_shared<RobotiqGripper2f140>(GRIPPER_ACTION_SERVER_NAME);

  TaskManager task_manager;
  task_manager.addController(CTRL_ID_ROBOT_JOINT_POSITION, joint_position_controller);
  task_manager.addController(CTRL_ID_GRIPPER, gripper_controller);

  auto callbacks = task_manager.generateCallbacks(task);

  // run task
  task_manager.execute(callbacks);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mimik_demo");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(1);
  spinner.start();

  using namespace mimik::task_builder;

  // Get config
  std::string filename;
  bool simulation;
  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(SIMULATION_PARAMETER, simulation);

  // MTC task
  using namespace moveit::task_constructor;

  // Construct Task
  // --------------
  Task t;
  t.stages()->setName("Navigate T100 HMI");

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

  scene->getScene()->getCollisionObjectMsg(lids[0], "thermocycler_lid_closed");
  scene->getScene()->getCollisionObjectMsg(lids[1], "thermocycler_lid1_open");
  scene->getScene()->getCollisionObjectMsg(lids[2], "thermocycler_lid2_open");

  scene->removeCollisionObject("thermocycler_lid_closed");
  scene->removeCollisionObject("thermocycler_lid1_open");

  auto cartesian_interpolation = std::make_shared<solvers::CartesianPath>();
  moveit::task_constructor::Stage* monitoring_stage_ptr;

  /**
   * Fixed State
   */
  if (simulation)
  {
    auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

    fixed_state->setIgnoreCollisions(true);
    fixed_state->setState(scene->getScene());
    monitoring_stage_ptr = fixed_state.get();  // Forward current_state on to grasp pose generator

    t.add(std::move(fixed_state));
  }

  /**
   * Current State + Add Collision Objects
   */
  else
  {
    /// Current State
    {
      auto current_state = std::make_unique<stages::CurrentState>("current state");

      t.add(std::move(current_state));
    }

    /// Add collision objects
    {
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Add World");

      std::vector<moveit_msgs::CollisionObject> collision_objs;
      scene->getScene()->getCollisionObjectMsgs(collision_objs);

      for (const auto& obj : collision_objs)
        stage->addObject(obj);

      monitoring_stage_ptr = stage.get();  // Forward current_state on to grasp pose generator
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

  /**
   * Move to Pre-Insert
   */
  {
    double pre_gap_size = 0.05;

    robotiq::gripper_2f140::moveToGap(*t.stages(), "gripper MoveToGap" + std::to_string(pre_gap_size), CTRL_ID_GRIPPER,
                                      pre_gap_size, 0.0, 0.25, 1.0);
  }

  /**
   * Monitoring stage
   */
  {
    auto stage = std::make_unique<stages::NoOp>("monitoring stage");
    monitoring_stage_ptr = stage.get();

    t.add(std::move(stage));
  }

  /**
   * Move to Pick
   */
  {
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);

    t.add(std::move(stage));
  }

  /**
   * Grasp Stylus
   */
  {
    std::string from_object = "robotiq_2f140_tcp";
    std::string to_object = "stylus/head/top";
    std::string group_name = "eef_gripper";
    std::string eef_name = "gripper";

    double angle_delta = 2 * M_PI / 4.0;
    double approach_min_distance = 0.01;
    double approach_max_distance = 0.05;
    double retreat_min_distance = 0.06;
    double retreat_max_distance = 0.1;
    double gap_size = 0.03;  // when object is grasped
    double gap_size_offset = 0.02;
    double tcp_frame_offset = Robotiq2f140::compute_tcp_frame_offset(gap_size);  // eef -x axis

    auto jmg = state.getJointModelGroup(group_name);

    auto from_object_offset = Eigen::Isometry3d::Identity();
    auto to_object_offset = Eigen::Isometry3d::Identity();
    to_object_offset.translation() = Eigen::Vector3d(tcp_frame_offset + 0.025, 0, 0);

    NamePairs attached_object_names{
      { "stylus", from_object },

    };
    NamePairs allow_collision_names{
      { "robotiq_2f140_right_fingertip_pad", "stylus" },
      { "robotiq_2f140_left_fingertip_pad", "stylus" },
    };

    auto approach_wrapper = std::make_unique<StageWrapper>();
    auto retreat_wrapper = std::make_unique<StageWrapper>();

    approach_wrapper->insertCallback(passthrough_controllers::executeTrajectory(CTRL_ID_ROBOT_JOINT_POSITION));
    retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(CTRL_ID_ROBOT_JOINT_POSITION));

    auto grasp_stage =
        robotiq::gripper_2f140::moveToGap("grasping object", CTRL_ID_GRIPPER, gap_size, gap_size_offset, 0.25, 1.0);

    graspObject(*t.stages(),                  //
                monitoring_stage_ptr,         //
                pilz_planner_lin,             //
                "grasp stylus",               //
                group_name,                   //
                eef_name,                     //
                from_object,                  //
                from_object_offset,           //
                to_object,                    //
                to_object_offset,             //
                angle_delta,                  //
                approach_min_distance,        //
                approach_max_distance,        //
                retreat_min_distance,         //
                retreat_max_distance,         //
                allow_collision_names,        //
                attached_object_names,        //
                std::move(grasp_stage),       //
                std::move(approach_wrapper),  //
                std::move(retreat_wrapper));  //
  }

  /**
   * Monitoring stage
   */
  {
    auto stage = std::make_unique<stages::NoOp>("monitoring stage");
    monitoring_stage_ptr = stage.get();

    t.add(std::move(stage));
  }

  /**
   * Move to Touchscreen Center
   */
  {
    auto stage = std::make_unique<stages::Connect>(
        "move to touchscreen", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);

    t.add(std::move(stage));
  }

  /**
   * Generate Insertion Pose
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateInsertionPose>("generate insertion pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setObject("thermocycler/touchscreen");
    stage->setObjectOffset([] {
      geometry_msgs::Pose pose;
      pose.position.x = -0.02;
      Eigen::Isometry3d offset;
      return pose;
    }());

    stage->setAngleDelta(2 * M_PI / 4.0);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("grasp pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);

    wrapper->setIKFrame("stylus/tip/insert/into");

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });
    t.add(std::move(wrapper));
  }

  // Keep relative offset wrt. the center
  double touchscreen_y_rel_offset = 0;
  double touchscreen_z_rel_offset = 0;

  /**
   * Move Above Incubate Button
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("MoveRel Pre Incubate button",
                                                                                  pilz_planner_lin);

    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = 0;
    direction.vector.y = -0.01425 - touchscreen_y_rel_offset;
    direction.vector.z = -0.0026 - touchscreen_z_rel_offset;

    touchscreen_y_rel_offset = direction.vector.y;
    touchscreen_z_rel_offset = direction.vector.z;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Allow collisions
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermocycler)");
    stage->allowCollisions("stylus", "thermocycler", true);

    t.add(std::move(stage));
  }

  /**
   * Press Incubate Button
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Push Incubate Btn", pilz_planner_lin);
    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = 0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Move Above Incubate Button
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Retreat Incubate Btn", pilz_planner_lin);
    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = -0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Disallow collisions
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermocycler)");
    stage->allowCollisions("stylus", "thermocycler", false);

    t.add(std::move(stage));
  }

  /**
   * Move Above Run Button
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("MoveRel Pre Run Btn", pilz_planner_lin);
    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = 0;
    direction.vector.y = -0.04675 - touchscreen_y_rel_offset;
    direction.vector.z = -0.0379 - touchscreen_z_rel_offset;

    touchscreen_y_rel_offset = direction.vector.y;
    touchscreen_z_rel_offset = direction.vector.z;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Allow collisions
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermocycler)");
    stage->allowCollisions("stylus", "thermocycler", true);

    t.add(std::move(stage));
  }

  /**
   * Press Run Button
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Push Run Btn", pilz_planner_lin);
    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = 0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Move Above Run Button
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Retreat Run Btn", pilz_planner_lin);
    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);
    stage->setGroup(ARM_GROUP_NAME);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler/touchscreen";
    direction.vector.x = -0.024;

    stage->setDirection(direction);

    t.add(std::move(stage));
  }

  /**
   * Disallow collisions
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "allow collision (stylus, thermocycler)");
    stage->allowCollisions("stylus", "thermocycler", false);

    t.add(std::move(stage));
  }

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

  // Run Task
  // --------
  executeTask(t);

  ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}
