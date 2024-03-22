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
#include <mimik_task_space/mtc/insert_object.h>

#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/noop.h>

#include <mimik_task_space/mtc/fzi_cartesian_controllers.h>
#include <mimik_task_space/mtc/cartesian_feedback.h>
#include <mimik_task_space/mtc/controller_manager.h>

#include <mimik_task_space/mtc/robot_joint_controller.h>
#include <mimik_task_space/mtc/property_names.h>
#include <mimik_task_space/controllers/execute_task.h>
#include <mimik_task_space/controllers/robot/mtc_execute_task_solution.h>
#include <mimik_task_space/controllers/tool/robotiq_2f140_gripper.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";

// Controllers
constexpr char ROBOT_JOINT_POSITION_CONTROLLER_NAME[] = "pos_joint_traj_controller";
constexpr char ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME[] = "gripper_my_cartesian_force_controller";
constexpr char GRIPPER_CONTROLLER_NAME[] = "gripper_controller";

// Action client
constexpr char MTC_ACTION_SERVER_NAME[] = "execute_task_solution";
constexpr char GRIPPER_ACTION_SERVER_NAME[] = "/robotiq/gripper";

/**
 * Execute task on a real robot
 */
void executeTask(moveit::task_constructor::Task& task)
{
  // Create controllers
  controllers::MtcExecuteTaskSolution joint_position_controller(MTC_ACTION_SERVER_NAME);
  controllers::Robotiq2f140Gripper gripper_controller(GRIPPER_ACTION_SERVER_NAME);

  controllers::ExecuteTaskManager manager;
  manager.addController(ROBOT_JOINT_POSITION_CONTROLLER_NAME, joint_position_controller);
  manager.addController(GRIPPER_CONTROLLER_NAME, gripper_controller);

  manager.generateCallbacks(task);
  auto& callbacks = manager.getExecuteCallbacks();

  // run task
  manager.execute(callbacks);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mimik_demo");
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
  t.stages()->setName("Grasp and Replace Stylus - Compliance");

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

  /**
   * Fixed State
   */
  if (simulation)
  {
    auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

    fixed_state->setIgnoreCollisions(true);
    fixed_state->setState(scene->getScene());
    stage_forward_ptr_ = fixed_state.get();  // Forward current_state on to grasp pose generator

    t.add(std::move(fixed_state));
  }
  /**
   * Current State + Add Collision Objects
   */
  else
  {
    /// Current State
    auto current_state = std::make_unique<stages::CurrentState>("current state");

    t.add(std::move(current_state));

    /// Add collision objects
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Add World");

    std::vector<moveit_msgs::CollisionObject> collision_objs;
    scene->getScene()->getCollisionObjectMsgs(collision_objs);

    for (const auto& obj : collision_objs)
      stage->addObject(obj);

    t.add(std::move(stage));
  }

  // Construct MTC Task
  // ------------------
  moveit::task_constructor::Stage* monitoring_stage_ptr;

  // Solvers
  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  /**
   * Move Gripper to Gap
   */
  double pre_gap_size = 0.05;
  {
    mtc::robotiq::gripper_2f140::moveToGap(*t.stages(), "gripper MoveToGap" + std::to_string(pre_gap_size),
                                           GRIPPER_CONTROLLER_NAME, pre_gap_size, 0.0, 0.25, 1.0);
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
   * Move to Pre-Grasp
   */
  {
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    mtc::FillProperty::robotJointController(stage->properties(), ROBOT_JOINT_POSITION_CONTROLLER_NAME);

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
    std::string controller_name = ROBOT_JOINT_POSITION_CONTROLLER_NAME;

    double angle_delta = 2 * M_PI / 4.0;
    double approach_min_distance = 0.01;
    double approach_max_distance = 0.05;
    double retreat_min_distance = 0.06;
    double retreat_max_distance = 0.1;
    double gap_size = 0.03;  // when object is grasped
    double gap_size_offset = 0.02;
    double tcp_frame_offset = Robotiq2f140::compute_tcp_frame_offset(gap_size);  // eef -x axis

    auto jmg = state.getJointModelGroup(group_name);

    auto object_offset = Eigen::Isometry3d::Identity();
    object_offset.translation() = Eigen::Vector3d(tcp_frame_offset + 0.025, 0, 0);

    mtc::NamePairs attached_object_names{
      { "stylus", from_object },

    };
    mtc::NamePairs allow_collision_names{
      { "robotiq_2f140_right_fingertip_pad", "stylus" },
      { "robotiq_2f140_left_fingertip_pad", "stylus" },
    };

    auto approach_stage_cb = mtc::CreateStageCallback::robotJointController(controller_name);
    auto retreat_stage_cb = mtc::CreateStageCallback::robotJointController(controller_name);

    auto grasp_stage = mtc::robotiq::gripper_2f140::moveToGap("grasping object", GRIPPER_CONTROLLER_NAME, gap_size,
                                                              gap_size_offset, 0.25, 1.0);

    mtc::graspObject(*t.stages(),             //
                     monitoring_stage_ptr,    //
                     pilz_planner_lin,        //
                     "grasp stylus",          //
                     group_name,              //
                     eef_name,                //
                     from_object,             //
                     to_object,               //
                     object_offset,           //
                     angle_delta,             //
                     approach_min_distance,   //
                     approach_max_distance,   //
                     retreat_min_distance,    //
                     retreat_max_distance,    //
                     allow_collision_names,   //
                     attached_object_names,   //
                     std::move(grasp_stage),  //
                     approach_stage_cb,       //
                     retreat_stage_cb);       //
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
   * Move to Pre-Insert Stylus
   */
  {
    auto stage = std::make_unique<stages::Connect>(
        "move to pre-insert stylus", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_lin } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    mtc::FillProperty::robotJointController(stage->properties(), ROBOT_JOINT_POSITION_CONTROLLER_NAME);

    t.add(std::move(stage));
  }

  /**
   * Insert Stylus to Enclosure
   */
  {
    std::string from_object = "stylus/tip/insert/into";  // link
    std::string to_object = "stylus_adapter/enclosure/insert/from";
    std::string group_name = "eef_gripper";
    std::string eef_name = "gripper";
    std::string controller_name = ROBOT_JOINT_POSITION_CONTROLLER_NAME;

    double angle_delta = 2 * M_PI;
    double pre_insert_distance = 0.015;
    double approach_min_distance = 0.06;
    double approach_max_distance = 0.1;
    double retreat_min_distance = 0.06;
    double retreat_max_distance = 0.1;

    auto jmg = state.getJointModelGroup(group_name);
    auto object_offset = Eigen::Isometry3d::Identity();

    mtc::NamePairs detach_object_names{
      { "stylus", "robotiq_2f140_tcp" },
    };
    mtc::NamePairs allow_collision_names{};

    // Position Controller
    auto pre_approach_stage_cb = mtc::CreateStageCallback::robotJointController(controller_name);

    /// Compliance controller
    mtc::StageCallback start_force_ctrl_cb;
    {
      mimik_task_space::CartesianPDGains cartesian_pd_gains;
      cartesian_pd_gains.trans_x.p = 0.01;
      cartesian_pd_gains.trans_y.p = 0.01;
      cartesian_pd_gains.trans_z.p = 0.025;
      cartesian_pd_gains.rot_x.p = 0.01;
      cartesian_pd_gains.rot_y.p = 0.01;
      cartesian_pd_gains.rot_z.p = 0.01;

      cartesian_controller_base::CartesianControllerConfig controller_config;
      controller_config.error_scale = 0.4;
      controller_config.iterations = 5;
      controller_config.publish_state_feedback = true;

      cartesian_controller_base::SpatialPoseConfig pose_config;
      pose_config.px = 0.045;  // tip bottom
      pose_config.py = 0;
      pose_config.pz = 0;
      pose_config.qx = 0;
      pose_config.qy = 0;
      pose_config.qz = 0;
      pose_config.qw = 1.0;

      geometry_msgs::WrenchStamped target_wrench;
      target_wrench.header.stamp = ros::Time::now();

      target_wrench.wrench.force.x = 0.0;
      target_wrench.wrench.force.y = 0.0;
      target_wrench.wrench.force.z = -5.0;

      target_wrench.wrench.torque.x = 0.0;
      target_wrench.wrench.torque.y = 0.0;
      target_wrench.wrench.torque.z = 0.0;

      start_force_ctrl_cb = mtc::CreateStageCallback::fziExecuteCartesianForceController(
          "fzi-cartesian-force-controller", cartesian_pd_gains, controller_config, pose_config, target_wrench);
    }

    /// wait until insertion has reached target wrench
    moveit::task_constructor::Stage::pointer cartesian_feedback_stage;
    {
      geometry_msgs::Wrench target_wrench;
      target_wrench.force.x = 5;
      double timeout = 5.0;

      cartesian_feedback_stage = mtc::CreateStage::waitUntilCartesianGoalIsReached(
          "wait until wrench Fx = 5 N", "cartesian-feedback", target_wrench, timeout);
    }

    /// stop cartesian force controller
    moveit::task_constructor::Stage::pointer stop_force_ctrl_stage;
    {
      controller_manager_msgs::SwitchController switch_controller;
      switch_controller.request.stop_controllers = { "fzi-cartesian-force-controller" };

      stop_force_ctrl_stage = mtc::CreateStage::controllerManagerSwitch("stop fzi cartesian controller",
                                                                        "controller-manager-switch", switch_controller);
    }

    /// Set cartesian force controller sequence in callback
    mtc::StageCallback approach_stage_cb;
    {
      mtc::CallbackGenerator generator;
      generator.insertCallback(start_force_ctrl_cb);
      generator.insertStageAfter(std::move(cartesian_feedback_stage));
      generator.insertStageAfter(std::move(stop_force_ctrl_stage));

      approach_stage_cb = generator.generateCallback();
    }

    /// Position Controller
    auto retreat_stage_cb = mtc::CreateStageCallback::robotJointController(controller_name);

    auto release_object = mtc::robotiq::gripper_2f140::openGripper(GRIPPER_CONTROLLER_NAME, 0.25, 1.0);

    mtc::insertObject(*t.stages(),                //
                      monitoring_stage_ptr,       //
                      pilz_planner_lin,           //
                      "insert object",            //
                      *jmg,                       //
                      group_name,                 //
                      eef_name,                   //
                      from_object,                //
                      to_object,                  //
                      object_offset,              //
                      angle_delta,                //
                      pre_insert_distance,        //
                      approach_min_distance,      //
                      approach_max_distance,      //
                      retreat_min_distance,       //
                      retreat_max_distance,       //
                      allow_collision_names,      //
                      detach_object_names,        //
                      std::move(release_object),  //
                      pre_approach_stage_cb,      //
                      approach_stage_cb,          //
                      retreat_stage_cb);          //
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
