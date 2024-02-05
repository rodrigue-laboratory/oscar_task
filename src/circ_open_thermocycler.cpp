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
   Desc: Pick and place task -> pcr to thermalcycler
*/

#include <variant>

// ROS
#include <ros/ros.h>

// Robotiq
#include <robotiq_2f_gripper_control/conversion.h>

// MBS
#include <moveit_benchmark_suite/mtc/pickplace_builder.h>
#include <moveit_benchmark_suite/mtc/pickplace_profiler.h>
#include <moveit_benchmark_suite/tools/rviz_visualization.h>

#include <moveit_benchmark_suite/utils.h>

#include <actionlib/client/simple_action_client.h>

#include <control_msgs/GripperCommandGoal.h>
#include <control_msgs/GripperCommandAction.h>

#include <controller_manager_msgs/SwitchController.h>
#include <controller_manager_msgs/ListControllers.h>

#include <moveit_benchmark_suite/io.h>
#include <moveit_benchmark_suite/planning.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char VISUALIZE_PARAMETER[] = "visualize";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";

int main(int argc, char** argv)
{
  ros::init(argc, argv, "pickplace_pcr_thermocycler");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(1);
  spinner.start();

  ros::ServiceClient ctrl_manager_client =
      nh.serviceClient<controller_manager_msgs::SwitchController>("/controller_manager/switch_controller");
  ros::ServiceClient list_controllers =
      nh.serviceClient<controller_manager_msgs::ListControllers>("/controller_manager/list_controllers");

  // Get config
  std::string filename;
  bool visualize;
  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(VISUALIZE_PARAMETER, visualize);

  // Read config
  ryml::Tree tree;
  ryml::NodeRef node = tree.rootref();

  auto substr = moveit_benchmark_suite::IO::loadFileToYAML(filename, node);
  if (substr.empty())
    return 0;

  // robot
  auto robot = std::make_shared<moveit_benchmark_suite::Robot>("ur3");
  moveit_msgs::RobotState state;
  node["robot"]["parameters"]["robot_state"] >> state;

  std::string r1;
  std::string r2;
  std::string r3;
  std::string r4;
  node["robot"]["resources"]["urdf"] >> r1;
  node["robot"]["resources"]["srdf"] >> r2;
  node["robot"]["resources"]["kinematics"] >> r3;
  node["robot"]["resources"]["joint_limits"] >> r4;

  bool ok = robot->initialize(r1, r2, r4, r3);
  if (!ok)
    return -16;

  // robot->initializeFromYAML(node["robot"]["resources"]);
  robot->setState(state);
  std::cout << state << std::endl;
  if (!robot->loadKinematics(ARM_GROUP_NAME, false))
    return -17;

  // cd
  std::string cd;
  node["collision_detector"] >> cd;

  // scene
  auto scene = std::make_shared<moveit_benchmark_suite::Scene>(robot->getModelConst());
  scene->setName("protocol-alpha");

  scene->getScene()->setCurrentState(*robot->getState());
  scene->setCollisionDetector(cd);

  std::string scene_resource;
  node["scene"] >> scene_resource;

  if (!scene->fromYAMLFile(scene_resource))
    return -18;

  // planning pipeline
  auto pipeline = std::make_shared<moveit_benchmark_suite::PlanningPipelineEmitter>(
      "/move_group", "/move_group/planning_pipelines/pilz");

  std::string pipeline_resource;
  node["pipeline"] >> pipeline_resource;

  {
    ryml::Tree t2;
    ryml::NodeRef n2 = t2.rootref();

    moveit_benchmark_suite::IO::loadFileToYAML(pipeline_resource, n2);
    std::cout << pipeline_resource << std::endl;
    std::cout << n2 << std::endl;

    pipeline->initializeFromYAML(n2);
  }
  // goal pose
  geometry_msgs::PoseStamped goal;
  node["pose_goal"] >> goal;

  // path constraint
  moveit_msgs::Constraints path_constraints;
  node["path_constraints"] >> path_constraints;

  // solver
  std::string planner;
  double goal_joint_tolerance;
  double goal_position_tolerance;
  double goal_orientation_tolerance;
  double max_velocity_scaling_factor;
  double max_acceleration_scaling_factor;

  node["solver"]["planner"] >> planner;
  node["solver"]["goal_joint_tolerance"] >> goal_joint_tolerance;
  node["solver"]["goal_position_tolerance"] >> goal_position_tolerance;
  node["solver"]["goal_orientation_tolerance"] >> goal_orientation_tolerance;
  node["solver"]["max_velocity_scaling_factor"] >> max_velocity_scaling_factor;
  node["solver"]["max_acceleration_scaling_factor"] >> max_acceleration_scaling_factor;

  // visualize
  moveit_benchmark_suite::tools::RVIZVisualization rviz;
  if (visualize)
    rviz.initialize(robot, scene);

  // MTC task

  using namespace moveit::task_constructor;

  moveit::task_constructor::Stage* stage_forward_ptr_ = nullptr;

  // Sampling planner
  auto sampling_planner = std::make_shared<solvers::PipelinePlanner>();
  sampling_planner->setProperty("goal_joint_tolerance", 1e-5);

  Task t;
  t.stages()->setName("Cartesian path");
  t.setRobotModel(robot->getModel());
  {
    auto fixed_state = std::make_unique<stages::FixedState>("current state");
    fixed_state->setState(scene->getScene());
    stage_forward_ptr_ = fixed_state.get();  // Forward current_state on to grasp pose generator

    t.add(std::move(fixed_state));
    t.setProperty("group", ARM_GROUP_NAME);
    t.setProperty("eef", "gripper");
  }
  moveit_msgs::RobotState hand_open_pose_;
  {  // Open Hand
    hand_open_pose_.is_diff = true;
    hand_open_pose_.joint_state.name.resize(1);
    hand_open_pose_.joint_state.name[0] = "robotiq_2f140_left_outer_knuckle_joint";
    hand_open_pose_.joint_state.position.resize(1);
    hand_open_pose_.joint_state.position[0] = 0.792;

    auto stage = std::make_unique<stages::MoveTo>("close hand", sampling_planner);
    stage->setGroup("gripper");
    stage->setGoal(hand_open_pose_);
    stage->setTimeout(2.0);

    stage_forward_ptr_ = stage.get();  // Forward current_state on to grasp pose generator
    t.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, sampling_planner } });
    stage->setTimeout(10.0);
    stage->properties().configureInitFrom(Stage::PARENT);
    t.add(std::move(stage));
  }

  auto parallel_container = std::make_unique<Alternatives>("Alternatives graps container");
  t.properties().exposeTo(parallel_container->properties(), { "eef", "group" });
  parallel_container->properties().configureInitFrom(Stage::PARENT, { "eef", "group" });

  for (std::size_t i = 0; i < 10; ++i)
  {
    {
      // Sample grasp pose
      auto stage = std::make_unique<stages::GenerateGraspPose>("generate grasp pose");
      stage->properties().configureInitFrom(Stage::PARENT);
      stage->properties().set("marker_ns", "grasp_pose");
      stage->setObject("lol");
      stage->setAngleDelta(2 * M_PI / 50);
      stage->setPreGraspPose(hand_open_pose_);
      stage->setMonitoredStage(stage_forward_ptr_);  // Hook into current state or previous place

      // Compute IK
      auto wrapper = std::make_unique<stages::ComputeIK>("grasp pose IK", std::move(stage));
      wrapper->setMaxIKSolutions(32);
      wrapper->setIgnoreCollisions(true);
      // wrapper->setMinSolutionDistance(1.0);
      wrapper->setIKFrame(Eigen::Isometry3d::Identity(), "robotiq_2f140_tcp");
      wrapper->properties().configureInitFrom(Stage::PARENT, { "eef", "group" });
      wrapper->properties().configureInitFrom(Stage::INTERFACE, { "target_pose" });
      wrapper->setGroup(ARM_GROUP_NAME);
      // t.add(std::move(wrapper));

      parallel_container->insert(std::move(wrapper));
    }
  }
  t.add(std::move(parallel_container));

  auto pilz_planner = std::make_shared<solvers::PipelinePlanner>("pilz");
  {
    pilz_planner->setPlannerId("CIRC");
    pilz_planner->setProperty("max_acceleration_scaling_factor", max_acceleration_scaling_factor);
    pilz_planner->setProperty("max_velocity_scaling_factor", max_velocity_scaling_factor);

    auto stage = std::make_unique<stages::MoveTo>("pilz", pilz_planner);
    stage->setGroup(ARM_GROUP_NAME);
    stage->setGoal(goal);
    stage->setPathConstraints(path_constraints);
    t.add(std::move(stage));
  }

  try
  {
    t.plan(200);
  }
  catch (moveit::task_constructor::InitStageException e)
  {
    ROS_ERROR_STREAM(e);
  }

  ros::waitForShutdown();
}
