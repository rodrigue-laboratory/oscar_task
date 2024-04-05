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
#include <mimik_task_space/mtc/robotiq/mtc_sensor_fts300.h>
#include <mimik_task_space/mtc/property_names.h>
#include <mimik_task_space/mtc/post_move_to_joint.h>
#include <mimik_task_space/mtc/utils.h>

#include <mimik_task_space/controllers/execute_task.h>
#include <mimik_task_space/controllers/robot/mtc_execute_task_solution.h>
#include <mimik_task_space/controllers/robot/fzi_cartesian_controllers.h>
#include <mimik_task_space/controllers/robot/plan_execute_joint_interpolation.h>
#include <mimik_task_space/controllers/tool/robotiq_2f140_gripper.h>
#include <mimik_task_space/controllers/tool/robotiq_fts300_sensor.h>
#include <mimik_task_space/controllers/feedback/cartesian_feedback.h>

#include <task_space_feedback/RelativePoseGoal.h>
#include <task_space_feedback/TwistGoal.h>
#include <task_space_feedback/WrenchGoal.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";

// Controllers
constexpr char ROBOT_JOINT_POSITION_CONTROLLER_NAME[] = "pos_joint_traj_controller";
constexpr char ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME[] = "gripper_my_cartesian_force_controller";

// Action client
constexpr char MTC_ACTION_SERVER_NAME[] = "execute_task_solution";
constexpr char GRIPPER_ACTION_SERVER_NAME[] = "/robotiq/gripper";
constexpr char FTS_SERVICE_SERVER_NAME[] = "/robotiq_ft_sensor/robotiq_ft_sensor_acc";

// Controller ID's
constexpr char CTRL_ID_ROBOT_JOINT_POSITION[] = "robot_joint_position_controller";
constexpr char CTRL_ID_ROBOT_CARTESIAN_FORCE_START[] = "robot_start_cartesian_force_controller";
constexpr char CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP[] = "robot_stop_cartesian_force_controller";
constexpr char CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH[] = "robot_cartesian_force_controller_send_wrench";
constexpr char CTRL_ID_ROBOT_POST_END_TRAJECTORY[] = "robot_post_end_trajectory";
constexpr char CTRL_ID_GRIPPER[] = "gripper_controller";
constexpr char CTRL_ID_FTS[] = "fts_controller";
constexpr char CTRL_ID_CARTESIAN_FEEDBACK_START[] = "cartesian_feedback_start";
constexpr char CTRL_ID_CARTESIAN_FEEDBACK_STOP[] = "cartesian_feedback_stop";
constexpr char CTRL_ID_CARTESIAN_FEEDBACK_GOAL[] = "cartesian_feedback_goal";

const std::string CARTESIAN_FEEDBACK_GOAL_GRIPPER_POSE_TOPIC =
    std::string("/") + std::string(ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME) + std::string("/current_pose");
const std::string CARTESIAN_FEEDBACK_GOAL_GRIPPER_TWIST_TOPIC =
    std::string("/") + std::string(ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME) + std::string("/current_twist");
const std::string CARTESIAN_FEEDBACK_GOAL_GRIPPER_WRENCH_TOPIC =
    std::string("/") + std::string(ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME) + std::string("/current_sensor_wrench");

/**
 * Execute task on a real robot
 */
void executeTask(moveit::task_constructor::Task& task, ros::NodeHandle& nh)
{
  auto manager = std::make_shared<controllers::ExecuteTaskManager>();

  controllers::MtcExecuteTaskSolution joint_position_controller(ROBOT_JOINT_POSITION_CONTROLLER_NAME,
                                                                MTC_ACTION_SERVER_NAME);
  controllers::FziCartesianForceControllerStart start_cartesian_force_controller(nh,
                                                                                 ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME);
  controllers::FziCartesianForceControllerSendWrench send_wrench_cartesian_force_controller(
      nh, ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME);
  controllers::FziCartesianForceControllerStop stop_cartesian_force_controller(ROBOT_CARTESIAN_FORCE_CONTROLLER_NAME);

  controllers::MoveToJointEndTrajectory post_joint_end_trajectopry(manager, CTRL_ID_ROBOT_JOINT_POSITION);

  controllers::Robotiq2f140Gripper gripper_controller(GRIPPER_ACTION_SERVER_NAME);
  controllers::RobotiqFTS300Sensor fts_controller(nh, FTS_SERVICE_SERVER_NAME);

  controllers::CartesianFeedbackStart start_cartesian_feedback(nh, "/task_space_feedback_server/start_feedback");
  controllers::CartesianFeedbackStop stop_cartesian_feedback(nh, "/task_space_feedback_server/stop_feedback");
  controllers::CartesianFeedbackGoal goal_cartesian_feedback(nh, "/task_space_feedback_server/get_pose_feedback",
                                                             "/task_space_feedback_server/get_twist_feedback",
                                                             "/task_space_feedback_server/get_wrench_feedback");

  manager->addController(CTRL_ID_ROBOT_JOINT_POSITION, joint_position_controller);
  manager->addController(CTRL_ID_ROBOT_CARTESIAN_FORCE_START, start_cartesian_force_controller);
  manager->addController(CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP, stop_cartesian_force_controller);
  manager->addController(CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH, send_wrench_cartesian_force_controller);
  manager->addController(CTRL_ID_ROBOT_POST_END_TRAJECTORY, post_joint_end_trajectopry);
  manager->addController(CTRL_ID_GRIPPER, gripper_controller);
  manager->addController(CTRL_ID_FTS, fts_controller);

  manager->addController(CTRL_ID_CARTESIAN_FEEDBACK_START, start_cartesian_feedback);
  manager->addController(CTRL_ID_CARTESIAN_FEEDBACK_STOP, stop_cartesian_feedback);
  manager->addController(CTRL_ID_CARTESIAN_FEEDBACK_GOAL, goal_cartesian_feedback);

  auto callbacks = manager->generateCallbacks(task);

  // run task
  manager->execute(callbacks);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "mimik_demo");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(5);
  spinner.start();

  // Get config
  std::string filename;
  bool simulation;
  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(SIMULATION_PARAMETER, simulation);

  /**
   * Fill in controllers used for the
   */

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

  /**
   * Fixed State
   */
  if (simulation)
  {
    auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

    fixed_state->setIgnoreCollisions(true);
    fixed_state->setState(scene->getScene());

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

  /**
   * Allow collision newport_base -> every collision objects wrt.
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Allow collision wrt. newport_tabletop");

    stage->allowCollisions("thermal_cycler", "newport_base", true);
    stage->allowCollisions("stylus_adapter", "newport_base", true);

    stage_forward_ptr_ = stage.get();  // Forward current_state on to grasp pose generator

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
   * Stop Cartesian Feedback
   */
  {
    auto stage = mtc::CreateStage::cartesianFeedbackStop("stop cartesian feedback", CTRL_ID_CARTESIAN_FEEDBACK_STOP);
    t.add(std::move(stage));
  }

  /**
   * Move Gripper to Gap
   */
  double pre_gap_size = 0.05;
  {
    mtc::robotiq::gripper_2f140::moveToGap(*t.stages(), "gripper MoveToGap" + std::to_string(pre_gap_size),
                                           CTRL_ID_GRIPPER, pre_gap_size, 0.0, 0.25, 1.0);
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

    mtc::FillProperty::robotJointController(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);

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

    auto object_offset = Eigen::Isometry3d::Identity();
    object_offset.translation() = Eigen::Vector3d(tcp_frame_offset + 0.025, 0, 0);

    mtc::NamePairs attached_object_names{
      { "stylus", from_object },

    };
    mtc::NamePairs allow_collision_names{
      { "robotiq_2f140_right_fingertip_pad", "stylus" },
      { "robotiq_2f140_left_fingertip_pad", "stylus" },
    };

    auto approach_stage_cb = std::make_unique<mtc::CallbackGenerator>();
    auto retreat_stage_cb = std::make_unique<mtc::CallbackGenerator>();

    approach_stage_cb->insertCallback(mtc::CreateStageCallback::robotJointController(CTRL_ID_ROBOT_JOINT_POSITION));
    retreat_stage_cb->insertCallback(mtc::CreateStageCallback::robotJointController(CTRL_ID_ROBOT_JOINT_POSITION));

    auto grasp_stage = mtc::robotiq::gripper_2f140::moveToGap("grasping object", CTRL_ID_GRIPPER, gap_size,
                                                              gap_size_offset, 0.25, 1.0);

    mtc::graspObject(*t.stages(),                   //
                     monitoring_stage_ptr,          //
                     pilz_planner_lin,              //
                     "grasp stylus",                //
                     group_name,                    //
                     eef_name,                      //
                     from_object,                   //
                     to_object,                     //
                     object_offset,                 //
                     angle_delta,                   //
                     approach_min_distance,         //
                     approach_max_distance,         //
                     retreat_min_distance,          //
                     retreat_max_distance,          //
                     allow_collision_names,         //
                     attached_object_names,         //
                     std::move(grasp_stage),        //
                     std::move(approach_stage_cb),  //
                     std::move(retreat_stage_cb));  //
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

    mtc::FillProperty::robotJointController(stage->properties(), CTRL_ID_ROBOT_JOINT_POSITION);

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

    double angle_delta = 2 * M_PI;
    double pre_approach_min_distance = 0.06;
    double pre_approach_max_distance = 0.1;
    double insert_distance = 0.015;
    double retreat_min_distance = 0.06;
    double retreat_max_distance = 0.1;

    auto jmg = state.getJointModelGroup(group_name);
    auto object_offset = Eigen::Isometry3d::Identity();

    mtc::NamePairs detach_object_names{
      { "stylus", "robotiq_2f140_tcp" },
    };
    mtc::NamePairs allow_collision_names{};

    auto pre_approach_stage_cb = std::make_unique<mtc::CallbackGenerator>();
    pre_approach_stage_cb->insertCallback(mtc::CreateStageCallback::robotJointController(CTRL_ID_ROBOT_JOINT_POSITION));

    /**
     * Approach stage sequence
     */
    auto approach_stage_cb = std::make_unique<mtc::CallbackGenerator>();
    {
      /// Tare FTS
      {
        auto stage = mtc::CreateStage::robotiqFTS300SensorTare("tare ft sensor", CTRL_ID_FTS);

        approach_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Start Cartesian Feedback
      {
        auto stage = mtc::CreateStage::cartesianFeedbackStart(
            "start cartesian feedback", CTRL_ID_CARTESIAN_FEEDBACK_START, CARTESIAN_FEEDBACK_GOAL_GRIPPER_POSE_TOPIC,
            CARTESIAN_FEEDBACK_GOAL_GRIPPER_TWIST_TOPIC, CARTESIAN_FEEDBACK_GOAL_GRIPPER_WRENCH_TOPIC);

        approach_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Compliance controller
      {
        mimik_task_space::CartesianPDGains cartesian_pd_gains;
        cartesian_pd_gains.trans_x.p = 0.025;
        cartesian_pd_gains.trans_y.p = 0.01;
        cartesian_pd_gains.trans_z.p = 0.01;
        cartesian_pd_gains.rot_x.p = 0.01;
        cartesian_pd_gains.rot_y.p = 0.01;
        cartesian_pd_gains.rot_z.p = 0.01;

        cartesian_controller_base::CartesianControllerConfig controller_config;
        controller_config.error_scale = 0.4;
        controller_config.iterations = 5;
        controller_config.publish_state_feedback = true;
        controller_config.state_feedback_hand_frame = true;

        cartesian_controller_base::SpatialPoseConfig pose_config;
        pose_config.px = 0.045;  // tip bottom
        pose_config.py = 0;
        pose_config.pz = 0;
        pose_config.qx = 0;
        pose_config.qy = 0;
        pose_config.qz = 0;
        pose_config.qw = 1.0;

        auto callback = mtc::CreateStageCallback::fziCartesianForceControllerStart(
            CTRL_ID_ROBOT_CARTESIAN_FORCE_START, cartesian_pd_gains, controller_config, pose_config);

        approach_stage_cb->insertCallback(callback);
      }

      /// Send target wrench
      {
        geometry_msgs::WrenchStamped target_wrench;
        target_wrench.header.stamp = ros::Time::now();

        target_wrench.wrench.force.x = 20.0;
        target_wrench.wrench.force.y = 0.0;
        target_wrench.wrench.force.z = 0.0;

        target_wrench.wrench.torque.x = 0.0;
        target_wrench.wrench.torque.y = 0.0;
        target_wrench.wrench.torque.z = 0.0;

        auto stage = mtc::CreateStage::fziCartesianForceControllerSendWrench(
            "send target wrench", CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH, target_wrench);

        approach_stage_cb->insertStageAfter(std::move(stage));
      }

      /// Cartesian Feedback Goal
      {
        double timeout = 15;
        task_space_feedback::WrenchGoal wrench;

        wrench.topic_name = CARTESIAN_FEEDBACK_GOAL_GRIPPER_WRENCH_TOPIC;
        wrench.check_force_x = true;
        wrench.goal.wrench.force.x = 18;  // Must be a little lower then the traget wrench

        auto stage = mtc::CreateStage::cartesianFeedbackGoal("cartesian feedback goal", CTRL_ID_CARTESIAN_FEEDBACK_GOAL,
                                                             task_space_feedback::RelativePoseGoal(),
                                                             task_space_feedback::TwistGoal(), wrench, timeout);
        approach_stage_cb->insertStageAfter(std::move(stage));
      }

      /// Stop cartesian force controller
      {
        auto stage = mtc::CreateStage::fziCartesianForceControllerStop("stop cartesian force controller",
                                                                       CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP);
        approach_stage_cb->insertStageAfter(std::move(stage));
      }

      /// Reset target wrench
      {
        geometry_msgs::WrenchStamped target_wrench;
        target_wrench.header.stamp = ros::Time::now();

        target_wrench.wrench.force.x = 0.0;
        target_wrench.wrench.force.y = 0.0;
        target_wrench.wrench.force.z = 0.0;

        target_wrench.wrench.torque.x = 0.0;
        target_wrench.wrench.torque.y = 0.0;
        target_wrench.wrench.torque.z = 0.0;

        auto stage = mtc::CreateStage::fziCartesianForceControllerSendWrench(
            "reset target wrench", CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH, target_wrench);

        approach_stage_cb->insertStageAfter(std::move(stage));
      }

      /// Stop cartesian feedback
      {
        auto stage =
            mtc::CreateStage::cartesianFeedbackStop("stop cartesian feedback", CTRL_ID_CARTESIAN_FEEDBACK_STOP);

        approach_stage_cb->insertStageAfter(std::move(stage));
      }
    }

    auto release_object = mtc::robotiq::gripper_2f140::openGripper(CTRL_ID_GRIPPER, 0.25, 1.0);

    /**
     * Pre-Retreat Stage sequence
     */

    auto pre_retreat_stage_cb = std::make_unique<mtc::CallbackGenerator>();
    {
      /// Tare FTS
      {
        auto stage = mtc::CreateStage::robotiqFTS300SensorTare("tare ft sensor", CTRL_ID_FTS);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Start Cartesian Feedback
      {
        auto stage = mtc::CreateStage::cartesianFeedbackStart(
            "start cartesian feedback", CTRL_ID_CARTESIAN_FEEDBACK_START, CARTESIAN_FEEDBACK_GOAL_GRIPPER_POSE_TOPIC,
            CARTESIAN_FEEDBACK_GOAL_GRIPPER_TWIST_TOPIC, CARTESIAN_FEEDBACK_GOAL_GRIPPER_WRENCH_TOPIC);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Compliance controller
      {
        mimik_task_space::CartesianPDGains cartesian_pd_gains;
        cartesian_pd_gains.trans_x.p = 0.025;
        cartesian_pd_gains.trans_y.p = 0.01;
        cartesian_pd_gains.trans_z.p = 0.01;
        cartesian_pd_gains.rot_x.p = 0.01;
        cartesian_pd_gains.rot_y.p = 0.01;
        cartesian_pd_gains.rot_z.p = 0.01;

        cartesian_controller_base::CartesianControllerConfig controller_config;
        controller_config.error_scale = 0.4;
        controller_config.iterations = 5;
        controller_config.publish_state_feedback = true;
        controller_config.state_feedback_hand_frame = true;

        cartesian_controller_base::SpatialPoseConfig pose_config;
        pose_config.px = 0;
        pose_config.py = 0;
        pose_config.pz = 0;
        pose_config.qx = 0;
        pose_config.qy = 0;
        pose_config.qz = 0;
        pose_config.qw = 1.0;

        auto stage =
            mtc::CreateStage::fziCartesianForceControllerStart("start fzi-controller",
                                                               CTRL_ID_ROBOT_CARTESIAN_FORCE_START, cartesian_pd_gains,
                                                               controller_config, pose_config);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Send target wrench
      {
        geometry_msgs::WrenchStamped target_wrench;
        target_wrench.header.stamp = ros::Time::now();

        target_wrench.wrench.force.x = -20.0;
        target_wrench.wrench.force.y = 0.0;
        target_wrench.wrench.force.z = 0.0;

        target_wrench.wrench.torque.x = 0.0;
        target_wrench.wrench.torque.y = 0.0;
        target_wrench.wrench.torque.z = 0.0;

        auto stage = mtc::CreateStage::fziCartesianForceControllerSendWrench(
            "send target wrench", CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH, target_wrench);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Cartesian Feedback Goal
      {
        double timeout = 15;
        task_space_feedback::RelativePoseGoal relative_pose;

        relative_pose.topic_name = CARTESIAN_FEEDBACK_GOAL_GRIPPER_POSE_TOPIC;
        relative_pose.check_position_x = true;
        relative_pose.goal.pose.position.x = -insert_distance;

        auto stage = mtc::CreateStage::cartesianFeedbackGoal("cartesian feedback goal", CTRL_ID_CARTESIAN_FEEDBACK_GOAL,
                                                             relative_pose, task_space_feedback::TwistGoal(),
                                                             task_space_feedback::WrenchGoal(), timeout);
        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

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

        auto stage = mtc::CreateStage::fziCartesianForceControllerSendWrench(
            "send target wrench", CTRL_ID_ROBOT_CARTESIAN_FORCE_SEND_WRENCH, target_wrench);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Stop cartesian force controller
      {
        auto stage = mtc::CreateStage::fziCartesianForceControllerStop("stop cartesian force controller",
                                                                       CTRL_ID_ROBOT_CARTESIAN_FORCE_STOP);
        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Stop cartesian feedback
      {
        auto stage =
            mtc::CreateStage::cartesianFeedbackStop("stop cartesian feedback", CTRL_ID_CARTESIAN_FEEDBACK_STOP);

        pre_retreat_stage_cb->insertStageBefore(std::move(stage));
      }

      /// Post end-trajectory Move to Joint Constraint
      {
        double max_distance = 0.5;

        auto callback = mtc::CreateStageCallback::postMoveToJointEndTrajectory(CTRL_ID_ROBOT_POST_END_TRAJECTORY,
                                                                               ARM_GROUP_NAME, max_distance);
        pre_retreat_stage_cb->insertCallback(callback);
      }
    }
    // auto pre_retreat_stage_cb = mtc::CreateStageCallback::robotJointController(CTRL_ID_ROBOT_JOINT_POSITION);
    auto retreat_stage_cb = std::make_unique<mtc::CallbackGenerator>();
    retreat_stage_cb->insertCallback(mtc::CreateStageCallback::robotJointController(CTRL_ID_ROBOT_JOINT_POSITION));

    mtc::insertReleaseObject(*t.stages(),                       //
                             monitoring_stage_ptr,              //
                             pilz_planner_lin,                  //
                             "insert object",                   //
                             *jmg,                              //
                             group_name,                        //
                             eef_name,                          //
                             from_object,                       //
                             to_object,                         //
                             object_offset,                     //
                             angle_delta,                       //
                             pre_approach_min_distance,         //
                             pre_approach_max_distance,         //
                             insert_distance,                   //
                             insert_distance,                   //
                             retreat_min_distance,              //
                             retreat_max_distance,              //
                             allow_collision_names,             //
                             detach_object_names,               //
                             std::move(release_object),         //
                             std::move(pre_approach_stage_cb),  //
                             std::move(approach_stage_cb),      //
                             std::move(pre_retreat_stage_cb),   //
                             std::move(retreat_stage_cb));      //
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
  executeTask(t, nh);

  ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}
