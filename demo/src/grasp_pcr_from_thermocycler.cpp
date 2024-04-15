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

  // Get config
  std::string filename;
  bool simulation;
  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(SIMULATION_PARAMETER, simulation);

  // MTC task
  using namespace mimik::task_builder;
  using namespace moveit::task_constructor;

  moveit::task_constructor::Stage* monitoring_stage_ptr = nullptr;

  // Construct Task
  // --------------
  Task t;
  t.stages()->setName("Grasp PRC from Thermocycler");

  t.loadRobotModel();
  t.setProperty("group", ARM_GROUP_NAME);
  t.setProperty("eef", "gripper");

  auto scene = std::make_shared<moveit_benchmark_suite::Scene>(t.getRobotModel());

  auto& state = scene->getCurrentState();

  // set valid start state for simulation
  std::map<std::string, double> positions = {
    { "ur3_elbow_joint", -0.86027279 },       { "ur3_shoulder_lift_joint", -1.84498755 },
    { "ur3_shoulder_pan_joint", -1.7373007 }, { "ur3_wrist_1_joint", 5.05552071 },
    { "ur3_wrist_2_joint", 1.689479 },        { "ur3_wrist_3_joint", 4.59492832 }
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

  if (simulation)
  {
    // Fixed state
    {
      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(scene->getScene());

      monitoring_stage_ptr = fixed_state.get();  // Forward current_state on to grasp pose generator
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

  moveit::task_constructor::Stage* initial_state_ptr;

  double pre_gap_size = 0.134;

  robotiq::gripper_2f140::moveToGap(*t.stages(), "gripper MoveToGap" + std::to_string(pre_gap_size), CTRL_ID_GRIPPER,
                                    pre_gap_size, 0.0, 0.25, 1.0);

  {  // Move-to pre-grasp
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_ptp } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    passthrough_controllers::executeTrajectory(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);

    t.add(std::move(stage));
  }

  std::string object_name = "pcr/parallel_planes_center";
  // std::string object_grasp_link = "pcr/parallel_planes_center";
  std::string object_grasp_link = "robotiq_2f140_tcp";
  // Eigen::Isometry3d object_grasp_offset;

  Eigen::Quaterniond q;
  q = Eigen::AngleAxisd(0, Eigen::Vector3d::UnitX()) * Eigen::AngleAxisd(-M_PI / 2.0, Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ());

  double gap_size = 0.12375;
  double tcp_frame_offset = Robotiq2f140::compute_tcp_frame_offset(gap_size);  // eef -x axis

  std::cout << "tcp frame offset = " << tcp_frame_offset << std::endl;

  Eigen::Isometry3d object_grasp_offset = Eigen::Isometry3d(q);

  object_grasp_offset.translation() =
      Eigen::Vector3d(-((0.0077 / 2.0) + 0.001) - tcp_frame_offset, 0,
                      0);  // wrt. the object frame, bottom plane(0.0077/2) and 1mm offset below

  std::string attached_object_name = "pcr_lid";
  std::set<std::string> attached_object_names{

    attached_object_name, "pcr"
  };

  std::vector<std::pair<std::string, std::string>> allow_collision_names{

    { "robotiq_2f140_right_fingertip_pad", "pcr" },
    { "robotiq_2f140_left_fingertip_pad", "pcr" },
    { "robotiq_2f140_right_fingertip_pad", attached_object_name },
    { "robotiq_2f140_left_fingertip_pad", attached_object_name },
  };

  // mtc::graspObject(t, "grasp_object", object_name, object_grasp_link, object_grasp_offset, pre_gap_size, gap_size,
  //                  initial_state_ptr, 2 * M_PI / 2, allow_collision_names, attached_object_names,
  //                  mtc::POS_JOINT_TRAJ_CONTROLLER_NAME);

  // Populate Stage ID
  // -----------------
  t.compute_stage_id();

  // Plan
  // ----
  try
  {
    t.plan(5);
  }
  catch (moveit::task_constructor::InitStageException e)
  {
    ROS_ERROR_STREAM(e);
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
