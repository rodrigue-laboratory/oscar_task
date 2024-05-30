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
   Desc: Insert a tip into the digital pipette shaft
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

#include <mimik/task_builder/system/insert.h>
#include <mimik/task_builder/system/aspirate_liquid.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/robot/cartesian_feedback.h>

#include <mimik/task_execution/task_manager.h>
#include <mimik/task_execution/robot/mtc_execute_task_solution.h>
#include <mimik/task_execution/robot/fzi_cartesian_controllers.h>
#include <mimik/task_execution/robot/move_to_solution.h>
#include <mimik/task_execution/robot/cartesian_feedback.h>
#include <mimik/task_execution/tool/robotiq_gripper_2f140.h>
#include <mimik/task_execution/tool/robotiq_sensor_ft300.h>
#include <mimik/task_execution/tool/mimik_pipette_p200.h>

#include <mimik/task_demo/constants.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";

/**
 * Execute task on a real robot
 */
void executeTask(moveit::task_constructor::Task& task, ros::NodeHandle& nh)
{
  using namespace mimik::task_execution;
  using namespace mimik::task_demo;

  auto manager = std::make_shared<TaskManager>();

  // Robot
  auto joint_position_controller = std::make_shared<MtcExecuteTaskSolution>(ROS_CONTROLLER::JOINT_POSITION_CONTROLLER,
                                                                            ROS_SERVER::MTC_ACTION_SERVER);
  auto start_force_controller = std::make_shared<fzi_cartesian_controllers::StartForceController>(
      nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);
  auto send_wrench =
      std::make_shared<fzi_cartesian_controllers::SendWrench>(nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);
  auto stop_force_controller = std::make_shared<fzi_cartesian_controllers::StopForceController>(
      ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);

  auto move_to_end_solution =
      std::make_shared<move_to_solution::MoveToEndTrajectory>(manager, CONTROLLER_ID::JOINT_POSITION_CONTROLLER);

  // Tools
  auto gripper_controller = std::make_shared<RobotiqGripper2f140>(ROS_SERVER::GRIPPER_ACTION_SERVER);
  auto fts_controller = std::make_shared<RobotiqSensorFT300>(nh, ROS_SERVER::FTS_SERVICE_SERVER);
  auto pipette_controller = std::make_shared<MimikPipetteP200>(ROS_SERVER::PIPETTE_ACTION_SERVER);

  // Feedback
  auto start_cartesian_feedback =
      std::make_shared<cartesian_feedback::StartFeedback>(nh, "/task_space_feedback_server/start_feedback");
  auto stop_cartesian_feedback =
      std::make_shared<cartesian_feedback::StopFeedback>(nh, "/task_space_feedback_server/stop_feedback");
  auto goal_cartesian_feedback =
      std::make_shared<cartesian_feedback::SendGoal>(nh, "/task_space_feedback_server/get_pose_feedback",
                                                     "/task_space_feedback_server/get_twist_feedback",
                                                     "/task_space_feedback_server/get_wrench_feedback");

  // Add controllers
  manager->addController(CONTROLLER_ID::JOINT_POSITION_CONTROLLER, joint_position_controller);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_START, start_force_controller);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP, stop_force_controller);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH, send_wrench);
  manager->addController(CONTROLLER_ID::MOVE_TO_SOLUTION_END_TRAJECTORY, move_to_end_solution);
  manager->addController(CONTROLLER_ID::GRIPPER_SEND_COMMAND, gripper_controller);
  manager->addController(CONTROLLER_ID::FTS_SEND_COMMAND, fts_controller);
  manager->addController(CONTROLLER_ID::PIPETTE_SEND_COMMAND, pipette_controller);

  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_START, start_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP, stop_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_SEND_GOAL, goal_cartesian_feedback);

  auto callbacks = manager->generateCallbacks(task);

  // run task
  manager->execute(callbacks);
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
  using namespace mimik::task_builder;
  using namespace moveit::task_constructor;
  using namespace mimik::task_demo;

  // Construct Task
  // --------------
  Task t;
  t.stages()->setName("Dispense liquid into well");

  t.loadRobotModel();
  t.setProperty("group", MOVEIT_PLANNING::PIPETTE_GROUP);
  t.setProperty("eef", MOVEIT_PLANNING::PIPETTE_EEF);

  auto scene = std::make_shared<moveit_benchmark_suite::Scene>(t.getRobotModel());

  auto& state = scene->getCurrentState();

  // set valid start state for simulation
  // std::map<std::string, double> positions = {
  //   { "ur3_elbow_joint", -1.382301 },    { "ur3_shoulder_lift_joint", -2.02 }, { "ur3_shoulder_pan_joint", -1.6468927
  //   }, { "ur3_wrist_1_joint", 5.34175471 }, { "ur3_wrist_2_joint", 1.0325368 },   { "ur3_wrist_3_joint", 5.45694644 }
  // };
  std::map<std::string, double> positions = {
    { "ur3_elbow_joint", 1.810013771057129 },            //
    { "ur3_shoulder_lift_joint", -1.8768027464496058 },  //
    { "ur3_shoulder_pan_joint", 0.4657556712627411 },    //
    {
        "ur3_wrist_1_joint",
        4.082522392272949,
    },  //
    {
        "ur3_wrist_2_joint",
        -1.8780882994281214,
    },                                            //
    { "ur3_wrist_3_joint", -4.3649999539004725 }  //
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

  // // Stop Feedback
  // {
  //   auto stage = cartesian_feedback::stopFeedback("stop cartesian feednback",
  //   CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP); t.add(std::move(stage));
  // }

  if (simulation)
  {
    // Fixed state
    {
      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(scene->getScene());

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

  /**
   * Allow collision newport_base -> every collision objects wrt.
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Allow collision wrt. newport_tabletop");

    stage->allowCollisions("thermocycler", "newport_base", true);
    stage->allowCollisions("tip_rack_adapter", "newport_base", true);

    monitoring_stage_ptr = stage.get();  // Forward current_state on to grasp pose generator

    t.add(std::move(stage));
  }

  // Construct MTC Task
  // ------------------

  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  const JointPositionControllerID joint_position_id{ .controller = CONTROLLER_ID::JOINT_POSITION_CONTROLLER };
  const FZICartesianForceControllerID force_controller_id{
    .start = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_START,
    .send_wrench = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH,
    .stop = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP
  };
  const RobotiqSensorFT300ID ft_sensor_id{ .send_command = CONTROLLER_ID::FTS_SEND_COMMAND };
  const CartesianFeedbackID feedback_id{ .start = CONTROLLER_ID::CARTESIAN_FEEDBACK_START,
                                         .send_goal = CONTROLLER_ID::CARTESIAN_FEEDBACK_SEND_GOAL,
                                         .stop = CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP };
  const MoveToSolutionID move_to_solution_id{ .end_trajectory = CONTROLLER_ID::MOVE_TO_SOLUTION_END_TRAJECTORY };
  const MimikPipetteP200ControllerID pipette_id{ .send_command = CONTROLLER_ID::PIPETTE_SEND_COMMAND };

  InsertTipToPipette insert_tip(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::BASE_LINK,
                                state, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE, joint_position_id,
                                force_controller_id, ft_sensor_id, feedback_id, move_to_solution_id);

  AspirateLiquid aspirate_liquid(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::BASE_LINK,
                                 ROBOT_LINK::PIPETTE_TCP_LINK, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE,
                                 joint_position_id, force_controller_id, ft_sensor_id, pipette_id, feedback_id,
                                 move_to_solution_id);

  EjectTipToBin eject_tip(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::PIPETTE_TCP_LINK,
                          joint_position_id, pipette_id);

  std::vector<std::string> object_id{
    "C1", "C2", "C3", "C4", "C5", "C6", "C7", "C8", "C9", "C10", "C11", "C12",
  };

  for (std::size_t i = 0; i < object_id.size(); ++i)
  {
    // /**
    //  * Monitoring stage
    //  */
    // {
    //   auto stage = std::make_unique<stages::NoOp>("monitoring stage");

    //   monitoring_stage_ptr = stage.get();

    //   t.add(std::move(stage));
    // }

    // /**
    //  * Connect to Task
    //  */
    // {
    //   auto stage = std::make_unique<stages::Connect>(
    //       "move to pre-insert",
    //       stages::Connect::GroupPlannerVector{ { MOVEIT_PLANNING::PIPETTE_GROUP, pilz_planner_lin } });
    //   stage->setTimeout(5.0);
    //   stage->properties().configureInitFrom(Stage::PARENT);

    //   passthrough_controllers::executeTrajectory(stage->properties(), CONTROLLER_ID::JOINT_POSITION_CONTROLLER);

    //   t.add(std::move(stage));
    // }
    /**
     * Insert Tip to Pipette
     */
    {
      std::string from = "pipette_tcp";
      std::string to = "tip_" + object_id[i] + "/head/top/insert/from";
      std::string to_parent = "tip_rack";

      insert_tip.setupNoContact(*t.stages(), monitoring_stage_ptr, pilz_planner_lin, from, to, to_parent);
    }

    /**
     * Dispense Liquid to Well
     */
    {
      std::string from = "tip_" + object_id[i] + "/tip/insert/into";
      std::string to = "pcr/container/" + object_id[i];

      Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
      to_offset.translate(Eigen::Vector3d(-0.0045, 0, 0));

      double pre_approach = 0.1;
      double approach = 0.005;
      double pre_retreat = approach;
      double retreat = 0.06;

      aspirate_liquid.setupNoContact(*t.stages(),                    //
                                     monitoring_stage_ptr,           //
                                     pilz_planner_lin,               //
                                     from,                           //
                                     Eigen::Isometry3d::Identity(),  //
                                     to,                             //
                                     to_offset,                      //
                                     pre_approach,                   //
                                     approach,                       //
                                     pre_retreat,                    //
                                     retreat,                        //
                                     0,                              //
                                     0);
    }

    /**
     * Eject Tip
     */
    {
      std::string from = "tip_" + object_id[i] + "/tip/insert/into";
      std::string to = "tip_bin";
      double pre_approach = 0.04;
      double approach = 0.04;
      double pre_retreat = 0.01;
      double retreat = 0.01;
      eject_tip.setupNoContact(*t.stages(),       //
                               pilz_planner_lin,  //
                               from,              //
                               to,
                               pre_approach,  //
                               approach,      //
                               pre_retreat,   //
                               retreat);
    }
  }

  t.compute_stage_id();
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
  executeTask(t, nh);

  ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}
