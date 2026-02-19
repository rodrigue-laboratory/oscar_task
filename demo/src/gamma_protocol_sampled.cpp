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
   Desc: Colony picking.
*/

// ROS
#include <oscar/task_builder/motion/approach_retreat.h>
#include <ros/ros.h>

#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/noop.h>

#include <oscar/task_builder/pause.h>
#include <oscar/task_builder/timeout.h>
#include <oscar/task_builder/primitive/approach_retreat_simple.h>
#include <oscar/task_builder/property_names.h>
#include <oscar/task_builder/system/push_button.h>
#include <oscar/task_builder/system/grasp.h>
#include <oscar/task_builder/system/insert.h>
#include <oscar/task_builder/system/aspirate_liquid.h>
// #include <oscar/task_builder/system/forward_pipette_sequence.h>
#include <oscar/task_builder/system/utilities.h>
#include <oscar/task_builder/robot/passthrough_controllers.h>
#include <oscar/task_builder/robot/cartesian_feedback.h>
#include <oscar/task_builder/robot/ur_robot_controllers.h>
#include <oscar/task_builder/tool/biorad_thermocycler_t100.h>
#include <oscar/task_builder/tool/udes_pipette_p200.h>
#include <oscar/task_builder/tool/robotiq_gripper_2f140.h>

#include <oscar/task_builder/sodf/sodf_to_moveit.h>

#include <oscar/task_builder/sodf/backligh_module.h>
#include <oscar/task_builder/sodf/electrophoresis.h>
#include <oscar/task_builder/sodf/newport.h>
#include <oscar/task_builder/sodf/pcr.h>
#include <oscar/task_builder/sodf/petri.h>
#include <oscar/task_builder/sodf/stylus.h>
#include <oscar/task_builder/sodf/thermocycler.h>
#include <oscar/task_builder/sodf/tip.h>
#include <oscar/task_builder/sodf/tube.h>

#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <sodf/geometry/transform.h>
#include <sodf/geometry/alignment.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/container.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/transform.h>
#include <sodf/conversion.h>

#include <oscar/task_execution/pause.h>
#include <oscar/task_execution/task_manager.h>
#include <oscar/task_execution/timeout.h>
#include <oscar/task_execution/robot/mtc_execute_task_solution.h>
#include <oscar/task_execution/robot/fzi_cartesian_controllers.h>
#include <oscar/task_execution/robot/move_to_solution.h>
#include <oscar/task_execution/robot/cartesian_feedback.h>
#include <oscar/task_execution/robot/ur_robot_controllers.h>
#include <oscar/task_execution/tool/robotiq_gripper_2f140.h>
#include <oscar/task_execution/tool/robotiq_sensor_ft300.h>
#include <oscar/task_execution/tool/udes_pipette_p200.h>

#include <opencv2/highgui/highgui.hpp>

#include <oscar/vision/realsense.h>
#include <oscar/vision/opencv.h>
#include <ros_colony_morphology/GetColonyMorphology.h>

#include <oscar/task_demo/constants.h>
#include <oscar/task/log.h>
#include <eigen_conversions/eigen_msg.h>
#include <moveit_msgs/GetPlanningScene.h>
#include <oscar/task_demo/robot_profile.h>

#include <oscar/task_builder/semantic/insert_tip.h>

#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/predicate_filter.h>
#include <moveit/task_constructor/stages/noop.h>

#include <oscar/task_builder/semantic/forward_pipette_sequence.h>
#include <oscar/task_builder/semantic/insert_tip.h>
#include <oscar/task_builder/semantic/aspirate_liquid.h>
#include <oscar/task_builder/semantic/dispense_liquid.h>
#include <oscar/task_builder/semantic/eject_tip.h>
#include <sodf/object.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ROBOT_MODEL_PARAMETER[] = "/robot_model";  // global

std::shared_ptr<oscar::task_execution::ur_robot_controllers::SetIO> ur_set_io;

std::shared_ptr<oscar::task_execution::TaskManager> createTaskManager(ros::NodeHandle& nh);
void buildObjects(sodf::ObjectMap& object_map, std::vector<moveit_msgs::CollisionObject>& collision_objects,
                  const oscar::task_demo::RobotProfile& robot_profile);

int main(int argc, char** argv)
{
  ros::init(argc, argv, "oscar_demo");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // Get config
  bool simulation;
  std::string robot;
  std::string filename;

  pnh.getParam(CONFIG_PARAMETER, filename);
  pnh.getParam(SIMULATION_PARAMETER, simulation);

  if (!pnh.getParam(ROBOT_MODEL_PARAMETER, robot))
    std::runtime_error("The robot parameter must be set (UR3, UR5 or Panda)");

  // MTC task
  using namespace oscar::task;
  using namespace oscar::task_builder;
  using namespace oscar::task_demo;
  using namespace moveit::task_constructor;

  // Logging
  logx::banner("Parameters");
  logx::section("robot      = " + robot);
  logx::section("protocol   = gamma");
  logx::section(std::string("simulation = ") + (simulation ? "true" : "false"));

  // Task Manager
  oscar::task_execution::TaskManagerPtr task_manager;
  if (!simulation)
    task_manager = createTaskManager(nh);

  // Robot profile for accomodating different robot models
  auto profile = makeProfile(robotModelFromString(robot));

  std::string merge_controller_id = "joint_position_controller";

  sodf::ObjectMap sodf_map;
  std::vector<moveit_msgs::CollisionObject> collision_objects;
  {
    logx::banner("Building Collision Objects");
    logx::ScopeTimer t("buildObjects");
    buildObjects(sodf_map, collision_objects, profile);
  }
  logx::section("objects = " + std::to_string(collision_objects.size()));

  // Construct Task
  // --------------
  logx::banner("Constructing Task 1");
  logx::Timer ltimer;
  ltimer.start("MTC");

  Task t1;
  t1.stages()->setName("Gamma Protocol (" + profile.robot_name + ")");

  t1.loadRobotModel();
  t1.setProperty("group", MOVEIT_PLANNING::ARM_GROUP);
  t1.setProperty("eef", MOVEIT_PLANNING::ARM_EEF);

  std::size_t max_solutions = 5;

  moveit::task_constructor::Stage* monitoring_stage_ptr;
  auto initial_scene = std::make_shared<planning_scene::PlanningScene>(t1.getRobotModel());
  auto initial_scene_const = std::const_pointer_cast<planning_scene::PlanningScene>(initial_scene);
  auto& state = initial_scene->getCurrentStateNonConst();
  std::map<std::string, double> start_joint_constraint;

  if (profile.model == RobotModel::UR3 || profile.model == RobotModel::UR5)
    start_joint_constraint = { { "ur_elbow_joint", 1.3243558 },     { "ur_shoulder_lift_joint", -1.4725343 },
                               { "ur_shoulder_pan_joint", 0.45 },   { "ur_wrist_1_joint", 4.13503406 },
                               { "ur_wrist_2_joint", -1.87919601 }, { "ur_wrist_3_joint", -1.2394979635821741 } };
  else if (profile.model == RobotModel::PANDA)
    start_joint_constraint = { { "panda_joint1", M_PI / 4.0 }, { "panda_joint2", -0.7752 }, { "panda_joint3", -0.3303 },
                               { "panda_joint4", -2.356 },     { "panda_joint5", -0.9909 }, { "panda_joint6", 1.8245 },
                               { "panda_joint7", 0 } };

  if (simulation)
  {
    // Fixed state
    {
      for (const auto& position : start_joint_constraint)
        state.setJointPositions(position.first, &position.second);

      for (const auto& object : collision_objects)
      {
        if (!initial_scene->processCollisionObjectMsg(object))
        {
          ROS_ERROR_STREAM("Cannot process collision object " << object.id);
          return 0;
        }
      }

      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(initial_scene);

      t1.add(std::move(fixed_state));
    }

    /**
     * Allow collision newport_base -> every collision objects wrt.
     */
    {
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
          "Allow collision wrt. newport_tabletop");

      for (const auto& co : collision_objects)
      {
        if (co.header.frame_id == "newport_tabletop")
          stage->allowCollisions(co.id, "newport_base", true);
      }

      stage->allowCollisions("thermocycler", "newport_base", true);

      monitoring_stage_ptr = stage.get();  // Forward current_state on to grasp pose generator

      t1.add(std::move(stage));
    }
  }

  else
  {
    // Remove all scene objects
    moveit::planning_interface::PlanningSceneInterface psi;
    {
      moveit_msgs::PlanningScene rm;
      rm.is_diff = true;
      rm.robot_state.is_diff = true;
      rm.robot_state.attached_collision_objects.resize(1);
      rm.robot_state.attached_collision_objects[0].object.operation = moveit_msgs::CollisionObject::REMOVE;
      rm.world.collision_objects.resize(1);
      rm.world.collision_objects[0].operation = moveit_msgs::CollisionObject::REMOVE;
      psi.applyPlanningScene(rm);

      if (!psi.applyCollisionObjects(collision_objects))
      {
        ROS_ERROR_STREAM("Failed to add collision object to planning scene");
        return -1;
      }
    }

    ros::ServiceClient client = nh.serviceClient<moveit_msgs::GetPlanningScene>("get_planning_scene");

    ros::Duration timeout(2.0);
    if (client.waitForExistence(timeout))
    {
      moveit_msgs::GetPlanningScene::Request req;
      moveit_msgs::GetPlanningScene::Response res;

      req.components.components =
          moveit_msgs::PlanningSceneComponents::SCENE_SETTINGS | moveit_msgs::PlanningSceneComponents::ROBOT_STATE |
          moveit_msgs::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS |
          moveit_msgs::PlanningSceneComponents::WORLD_OBJECT_NAMES |
          moveit_msgs::PlanningSceneComponents::WORLD_OBJECT_GEOMETRY | moveit_msgs::PlanningSceneComponents::OCTOMAP |
          moveit_msgs::PlanningSceneComponents::TRANSFORMS |
          moveit_msgs::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX |
          moveit_msgs::PlanningSceneComponents::LINK_PADDING_AND_SCALING |
          moveit_msgs::PlanningSceneComponents::OBJECT_COLORS;

      if (client.call(req, res))
      {
        initial_scene->setPlanningSceneMsg(res.scene);

        const auto& world = initial_scene->getWorld();
        const auto& obj = world->getObject("thermocycler");

        for (std::size_t i = 0; i < obj->shape_poses_.size(); ++i)
        {
          ROS_ERROR_STREAM("shape_pose" << i << ":\n" << obj->shape_poses_[i].matrix());
        }
        for (std::size_t i = 0; i < obj->global_shape_poses_.size(); ++i)
        {
          ROS_ERROR_STREAM("global shape_pose" << i << ":\n" << obj->global_shape_poses_[i].matrix());
        }

        for (const auto& object : res.scene.world.collision_objects)
        {
          if (object.id == "thermocycler")
          {
            for (std::size_t i = 0; i < object.mesh_poses.size(); ++i)
            {
              ROS_ERROR_STREAM("thermocycler mesh" << i << ":");
              ROS_ERROR_STREAM("  position = " << object.mesh_poses[i].position);
              ROS_ERROR_STREAM("  position = " << object.mesh_poses[i].orientation);
            }
          }
        }
      }
      else
      {
        throw std::runtime_error("could not get planning scene from service");
      }
    }

    // Current State
    {
      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(initial_scene);

      t1.add(std::move(fixed_state));
    }

    /**
     * Allow collision newport_base -> every collision objects wrt.
     */
    {
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
          "Allow collision wrt. newport_tabletop");

      for (const auto& co : collision_objects)
      {
        if (co.header.frame_id == "newport_tabletop")
          stage->allowCollisions(co.id, "newport_base", true);
      }
      stage->allowCollisions("thermocycler", "newport_base", true);

      monitoring_stage_ptr = stage.get();  // Forward current_state on to grasp pose generator

      t1.add(std::move(stage));
    }

    {  // Add collision objects
       // auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Add World");

      // for (const auto& object : collision_objects)
      //   stage->addObject(object);

      // t1.add(std::move(stage));
    }
  }

  // Construct MTC Task
  // ------------------

  // auto pilz_planner_lin = std::make_shared<solvers::PipelinePlanner>("ompl");
  // pilz_planner_lin->setPlannerId("RRTConect");
  // pilz_planner_lin->setTimeout(20.0);

  auto cartesian_path_twist = std::make_shared<solvers::CartesianPath>();
  cartesian_path_twist->properties().set("max_eef_rotation", 0.02);
  cartesian_path_twist->properties().set("max_eef_translation", 0.0);
  // cartesian_path_twist->properties().set("translational_precision", 0.001);
  // cartesian_path_twist->properties().set("rotational_precision", 0.001);
  // cartesian_path_twist->properties().set("max_resolution", 1e-7);

  // auto cartesian_path_twist =
  //     std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  // cartesian_path_twist->setPlannerId("LIN");
  cartesian_path_twist->setProperty("max_velocity_scaling_factor", 0.5);
  cartesian_path_twist->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_lin = std::make_shared<solvers::CartesianPath>();
  pilz_planner_lin->properties().set("max_eef_rotation", 0.0);
  // p.declare<double>("translational_precision", 0.001, "step size between consecutive waypoints");
  // p.declare<double>("rotational_precision", 0.01, "step size between consecutive waypoints");
  // p.declare<double>("max_resolution", 1e-5, "step size between consecutive waypoints");

  // p.declare<double>("max_eef_translation", 0.01, "step size between consecutive waypoints");
  // p.declare<double>("max_eef_rotation", 3.5 * 0.01, "step size between consecutive waypoints");

  // auto pilz_planner_lin =
  //     std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  // pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.5);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_circ =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

  auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();
  joint_interpolation->setProperty("max_velocity_scaling_factor", 0.5);
  joint_interpolation->setProperty("max_acceleration_scaling_factor", 0.25);

  const JointPositionControllerID joint_position_id{ .controller = CONTROLLER_ID::JOINT_POSITION_CONTROLLER };
  const FZICartesianForceControllerID force_controller_pipette_id{
    .start = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_START,
    .send_wrench = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH,
    .stop = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP
  };
  const FZICartesianForceControllerID force_controller_gripper_id{
    .start = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_START,
    .send_wrench = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_SEND_WRENCH,
    .stop = CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_STOP
  };
  const RobotiqSensorFT300ID ft_sensor_id{ .send_command = CONTROLLER_ID::FTS_SEND_COMMAND };
  const CartesianFeedbackID feedback_id{ .start = CONTROLLER_ID::CARTESIAN_FEEDBACK_START,
                                         .send_goal = CONTROLLER_ID::CARTESIAN_FEEDBACK_SEND_GOAL,
                                         .stop = CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP };
  const MoveToSolutionID move_to_solution_id{ .end_trajectory = CONTROLLER_ID::MOVE_TO_SOLUTION_END_TRAJECTORY };
  const UdeSPipetteP200ControllerID pipette_id{ .send_command = CONTROLLER_ID::PIPETTE_SEND_COMMAND };

  const RobotiqGripper2f140ID gripper_id{ .send_command = CONTROLLER_ID::GRIPPER_SEND_COMMAND };

  const RobotSetPayloadID robot_set_payload_id{ .send_command = CONTROLLER_ID::ROBOT_SET_PAYLOAD };

  InsertTipToPipette insert_tip(MOVEIT_PLANNING::ARM_GROUP, MOVEIT_PLANNING::ARM_EEF, ROBOT_LINK::BASE_LINK, state,
                                ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE, joint_position_id,
                                force_controller_pipette_id, ft_sensor_id, feedback_id, move_to_solution_id,
                                ROBOT_LINK::PIPETTE_TOUCH_LINKS);

  AspirateLiquid aspirate_liquid(MOVEIT_PLANNING::ARM_GROUP, MOVEIT_PLANNING::ARM_EEF, ROBOT_LINK::BASE_LINK,
                                 ROBOT_LINK::PIPETTE_TCP_LINK, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE,
                                 joint_position_id, force_controller_pipette_id, ft_sensor_id, pipette_id, feedback_id,
                                 move_to_solution_id);
  DispenseLiquid dispense_liquid(MOVEIT_PLANNING::ARM_GROUP, MOVEIT_PLANNING::ARM_EEF, ROBOT_LINK::BASE_LINK,
                                 ROBOT_LINK::PIPETTE_TCP_LINK, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE,
                                 joint_position_id, force_controller_pipette_id, ft_sensor_id, pipette_id, feedback_id,
                                 move_to_solution_id);

  EjectTipToBin eject_tip(MOVEIT_PLANNING::ARM_GROUP, MOVEIT_PLANNING::ARM_EEF, ROBOT_LINK::PIPETTE_TCP_LINK,
                          joint_position_id, pipette_id);

  // ForwardPipetteSequence forward_pipette_sequence(insert_tip, aspirate_liquid, dispense_liquid, eject_tip, pipette_id);

  GraspObjectFromGripper grasp_object(MOVEIT_PLANNING::ARM_GROUP, MOVEIT_PLANNING::ARM_EEF, joint_position_id,
                                      gripper_id, robot_set_payload_id);

  UngraspObjectFromGripper ungrasp_release_object(MOVEIT_PLANNING::ARM_GROUP,                          //
                                                  MOVEIT_PLANNING::ARM_EEF,                            //
                                                  ROBOT_LINK::BASE_LINK,                               //
                                                  ROBOT_LINK::GRIPPER_TCP_LINK,                        //
                                                  ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER,  //
                                                  joint_position_id,                                   //
                                                  force_controller_gripper_id,                         //
                                                  ft_sensor_id,                                        //
                                                  gripper_id,                                          //
                                                  feedback_id,                                         //
                                                  move_to_solution_id,                                 //
                                                  robot_set_payload_id);                               //

  PushButtonFromStylus push_button = PushButtonFromStylus(MOVEIT_PLANNING::ARM_GROUP,  //
                                                          MOVEIT_PLANNING::ARM_EEF,    //
                                                          joint_position_id);

  // Params
  const double volume_offset_1st_stop = 5.0e-06;  // 5 uL

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_thermo
  // {
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.1,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.06,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.2,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 3.5,
  //     .target_force_feedback = 3,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.001,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_on_thermo{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },
  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.03,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,
  //   .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.03,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,
  //   .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_electrophoresis{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  // },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.015,
  //     .pre_retreat = 0.015,
  //     .retreat = 0.15,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_electrophoresis{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.1,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.15,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.001,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.15,
  //     .approach = 0.03,
  //     .pre_retreat = 0.03,
  //     .retreat = 0.1,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };
  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_petri{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,
  //   .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.015,
  //     .pre_retreat = 0.015,
  //     .retreat = 0.15,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.0,
  //   .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0),
  //   sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)), .dispense_to_offset = sodf::RPY(M_PI_2, 0, 0),

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_petri{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.001,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,
  //   .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.015,
  //     .pre_retreat = 0.015,
  //     .retreat = 0.15,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.0,
  //   .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),
  //   .dispense_to_offset = sodf::RPY(-M_PI_2, 0, 0).pretranslate(Eigen::Vector3d(-0.0015,0,0)),

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };
  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_petri_to_thermo{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,
  //   .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::WITH_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.0,
  //   // .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),
  //   // .dispense_to_offset = sodf::RPY(-M_PI_2, 0, 0).pretranslate(Eigen::Vector3d(-0.0015,0,0)),

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_gel{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.2,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.1,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.015,
  //     .pre_retreat = 0.015,
  //     .retreat = 0.15,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  // },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  // const oscar::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_gel{
  //   // insert phase
  //   .insert_distance = {
  //     .pre_approach = 0.06,  //
  //     .approach = 0.006,     //
  //     .pre_retreat = 0.006,  //
  //     .retreat = 0.1,        //
  //   },

  //   .insert_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,
  //   .insert_contact_force = {
  //     .target_force = 20,
  //     .error_scale = 0.4,
  //   },

  //   // aspirate phase
  //   .aspirate_distance = {
  //     .pre_approach = 0.1,
  //     .approach = 0.005,
  //     .pre_retreat = 0.005,
  //     .retreat = 0.15,
  //   },

  //   .aspirate_approach_contact = oscar::task_builder::ApproachContactType::ALTERNATE,  //
  //   .aspirate_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.001,
  //   },
  //   .aspirate_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .aspirate_below_liquid_distance = 0.005,

  //   // dispense phase
  //   .dispense_distance = {
  //     .pre_approach = 0.15,
  //     .approach = 0.03,
  //     .pre_retreat = 0.03,
  //     .retreat = 0.1,
  //   },

  //   .dispense_approach_contact = oscar::task_builder::ApproachContactType::NO_CONTACT,  //
  //   .dispense_contact_force = {
  //     .target_force = 5.5,
  //     .target_force_feedback = 4.5,
  //     .error_scale = 0.4,
  //     .retreat_offset = 0.0005,
  //   },
  //   .dispense_contact_criteria = {
  //     .min_distance_above_bottom = 0.005,
  //   },
  //   .dispense_below_liquid_distance = 0.005,

  //   // eject phase
  //   .eject_distance = {
  //     .pre_approach = 0.0,
  //     .approach = 0.1,
  //     .pre_retreat = 0.0,
  //     .retreat = 0.1,
  //   },
  // };

  {
    auto stage = cartesian_feedback::stopFeedback("stop cartesian feedback", feedback_id.stop);
    t1.add(std::move(stage));
  }
  {
    auto stage = pipette_p200::ejectTip("eject tip", pipette_id.send_command, 0.01);
    t1.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to start state", joint_interpolation);

    // Set controller id to the post controller id

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);

    stage->setGoal(start_joint_constraint);
    stage->setGroup(MOVEIT_PLANNING::ARM_GROUP);

    t1.add(std::move(stage));
  }
  /**
   * Open Thermocycler
   */
  {
    biorad::thermocycler_t100::openLid(*t1.stages(),                  //
                                       MOVEIT_PLANNING::ARM_GROUP,    //
                                       ROBOT_LINK::GRIPPER_TCP_LINK,  //
                                       pilz_planner_lin,              //
                                       pilz_planner_circ,             //
                                       joint_position_id,             //
                                       gripper_id,                    //
                                       sodf_map,                      //
                                       "thermocycler");               //
  }

  /**
   * Grasp PCR Lid
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "pcr_lid/grasp/wide";

    auto to_offset = sodf::RPY(M_PI, 0, 0);

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t1.stages(),          //
                                pilz_planner_lin,      //
                                sodf_map,              //
                                from,                  //
                                to,                    //
                                to_offset,             //
                                approach,              //
                                retreat,               //
                                grasp_speed,           //
                                grasp_force_scaling);  //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "pcr_lid";
    direction.vector.x = -0.2;
    direction.vector.z = 0.05;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::ARM_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t1.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  Stage* initial_state_ptr = nullptr;
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace(profile.end_joint, -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::ARM_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    initial_state_ptr = stage.get();

    t1.add(std::move(stage));
  }

  {
    auto connect = std::make_unique<moveit::task_constructor::stages::Connect>(
        "connect", moveit::task_constructor::stages::Connect::GroupPlannerVector{
                       { MOVEIT_PLANNING::ARM_GROUP, pilz_planner_lin } });

    connect->setTimeout(5.0);
    connect->properties().configureInitFrom(Stage::PARENT);

    t1.add(std::move(connect));
  }

  // Pipette 75 uL from 2X_Mix to MM
  {
    using namespace oscar::task_builder::semantic;

    TaskContext ctx;

    ctx.solver = pilz_planner_lin;
    ctx.planning_group = MOVEIT_PLANNING::ARM_GROUP;
    ctx.end_effector = MOVEIT_PLANNING::ARM_EEF;

    ctx.eef_link = ROBOT_LINK::PIPETTE_TCP_LINK;
    ctx.eef_touch_links = ROBOT_LINK::PIPETTE_TOUCH_LINKS;

    ForwardPipetteSequence::Config cfg;

    // ------------------------------------------------------------
    // Configure volumes
    // ------------------------------------------------------------

    cfg.aspirate.volume = 75.0e-06;
    cfg.aspirate.speed = 0.001;

    cfg.dispense.volume = 75.0e-06;
    cfg.dispense.speed = 0.001;

    // Optional composite tuning
    cfg.do_insert = true;
    cfg.do_aspirate = true;
    cfg.do_dispense = true;
    cfg.do_eject = true;

    // ------------------------------------------------------------
    // Build sequence
    // ------------------------------------------------------------

    ForwardPipetteSequence::build(*t1.stages(),
                                  nullptr,  // monitoring stage (if none)
                                  ctx, sodf_map,

                                  // Insert tip
                                  FrameSpec{ "pipette_tcp" }, FrameSpec{ "tip_C1/insert/head/top/from" },

                                  // Aspirate
                                  FrameSpec{ "tip_C1/insert/tip/into" }, FrameSpec{ "tube_2xmix/container" },

                                  // Dispense
                                  FrameSpec{ "tip_C1/insert/tip/into" }, FrameSpec{ "pcr/container/E3" },

                                  // Eject
                                  FrameSpec{ "tip_C1/insert/tip/into" }, FrameSpec{ "tip_bin/top" },

                                  cfg);
  }

  // Pipette 45 uL from Water to MM

  {
    using namespace oscar::task_builder::semantic;

    TaskContext ctx;
    ctx.solver = pilz_planner_lin;
    ctx.planning_group = MOVEIT_PLANNING::ARM_GROUP;
    ctx.end_effector = MOVEIT_PLANNING::ARM_EEF;
    ctx.eef_link = ROBOT_LINK::PIPETTE_TCP_LINK;
    ctx.eef_touch_links = ROBOT_LINK::PIPETTE_TOUCH_LINKS;

    ForwardPipetteSequence::Config cfg;

    // Volumes
    cfg.aspirate.volume = 45.0e-06;
    cfg.aspirate.speed = 0.001;

    cfg.dispense.volume = 45.0e-06;
    cfg.dispense.speed = 0.001;

    // Enable stages
    cfg.do_insert = true;
    cfg.do_aspirate = true;
    cfg.do_dispense = true;
    cfg.do_eject = true;

    ForwardPipetteSequence::build(*t1.stages(), nullptr, ctx, sodf_map,

                                  // Insert
                                  FrameSpec{ "pipette_tcp" }, FrameSpec{ "tip_C2/insert/head/top/from" },

                                  // Aspirate
                                  FrameSpec{ "tip_C2/insert/tip/into" }, FrameSpec{ "pcr/container/E5" },

                                  // Dispense
                                  FrameSpec{ "tip_C2/insert/tip/into" }, FrameSpec{ "pcr/container/E3" },

                                  // Eject
                                  FrameSpec{ "tip_C2/insert/tip/into" }, FrameSpec{ "tip_bin/top" },

                                  cfg);
  }

  // Pipette 6 uL from Primer_F to MM
  {
    using namespace oscar::task_builder::semantic;

    TaskContext ctx;
    ctx.solver = pilz_planner_lin;
    ctx.planning_group = MOVEIT_PLANNING::ARM_GROUP;
    ctx.end_effector = MOVEIT_PLANNING::ARM_EEF;
    ctx.eef_link = ROBOT_LINK::PIPETTE_TCP_LINK;
    ctx.eef_touch_links = ROBOT_LINK::PIPETTE_TOUCH_LINKS;

    ForwardPipetteSequence::Config cfg;

    cfg.aspirate.volume = 6.0e-06;
    cfg.aspirate.speed = 0.001;

    cfg.dispense.volume = 6.0e-06;
    cfg.dispense.speed = 0.001;

    cfg.do_insert = true;
    cfg.do_aspirate = true;
    cfg.do_dispense = true;
    cfg.do_eject = true;

    ForwardPipetteSequence::build(*t1.stages(), nullptr, ctx, sodf_map,

                                  FrameSpec{ "pipette_tcp" }, FrameSpec{ "tip_C3/insert/head/top/from" },

                                  FrameSpec{ "tip_C3/insert/tip/into" }, FrameSpec{ "pcr/container/E1" },

                                  FrameSpec{ "tip_C3/insert/tip/into" }, FrameSpec{ "pcr/container/E3" },

                                  FrameSpec{ "tip_C3/insert/tip/into" }, FrameSpec{ "tip_bin/top" },

                                  cfg);
  }

  // Pipette 6 uL from Primer_R to MM
  {
    using namespace oscar::task_builder::semantic;

    TaskContext ctx;
    ctx.solver = pilz_planner_lin;
    ctx.planning_group = MOVEIT_PLANNING::ARM_GROUP;
    ctx.end_effector = MOVEIT_PLANNING::ARM_EEF;
    ctx.eef_link = ROBOT_LINK::PIPETTE_TCP_LINK;
    ctx.eef_touch_links = ROBOT_LINK::PIPETTE_TOUCH_LINKS;

    ForwardPipetteSequence::Config cfg;

    cfg.aspirate.volume = 6.0e-06;
    cfg.aspirate.speed = 0.001;

    cfg.dispense.volume = 6.0e-06;
    cfg.dispense.speed = 0.001;

    // Mixing parameters
    // cfg.mix.enable  = true;
    // cfg.mix.volume  = 50.0e-06;
    // cfg.mix.speed   = 0.005;
    // cfg.mix.cycles  = 5;

    cfg.do_insert = true;
    cfg.do_aspirate = true;
    cfg.do_dispense = true;
    cfg.do_eject = true;

    ForwardPipetteSequence::build(*t1.stages(), nullptr, ctx, sodf_map,

                                  FrameSpec{ "pipette_tcp" }, FrameSpec{ "tip_C4/insert/head/top/from" },

                                  FrameSpec{ "tip_C4/insert/tip/into" }, FrameSpec{ "pcr/container/F1" },

                                  FrameSpec{ "tip_C4/insert/tip/into" }, FrameSpec{ "pcr/container/E3" },

                                  FrameSpec{ "tip_C4/insert/tip/into" }, FrameSpec{ "tip_bin/top" },

                                  cfg);
  }

  // Create context
  // {
  //   TaskContext ctx;

  //   ctx.solver = pilz_planner_lin;
  //   ctx.planning_group = MOVEIT_PLANNING::ARM_GROUP;
  //   ctx.end_effector = MOVEIT_PLANNING::ARM_EEF;

  //   ctx.eef_link = ROBOT_LINK::PIPETTE_TCP_LINK;
  //   ctx.eef_touch_links = ROBOT_LINK::PIPETTE_TOUCH_LINKS;

  //   FrameSpec source = { "pipette_tcp" };
  //   FrameSpec target = { "tip_C1/insert/head/top/from" };

  //   semantic::InsertTip::build(*t1.stages(),
  //                              initial_state_ptr,  // monitoring stage optional
  //                              ctx,                //
  //                              sodf_map, source, target);
  // }

  ltimer.stop();

  // ----
  try
  {
    logx::banner("Planning Task 1");
    logx::section("max solutions = " + std::to_string(max_solutions));
    logx::ScopeTimer ltimer("task.plan");

    if (!t1.plan(max_solutions))
    {
      logx::fail("Planning failed");
      logx::info("Waiting for shutdown (Press CTL-C to quit)");
      ros::waitForShutdown();
      return 0;
    }
  }
  catch (moveit::task_constructor::InitStageException e)
  {
    ROS_ERROR_STREAM(e);

    std::cout << "\n===== MTC INIT ERROR =====\n";
    std::cout << e.what() << std::endl;
    std::cout << "==========================\n";

    std::cout << "\n===== TASK STATE =====\n";
    t1.printState();
    std::cout << "======================\n";

    logx::fail(e.what());
    logx::info("Waiting for shutdown (Press CTL-C to quit)");
    ros::waitForShutdown();
    return 0;
  }

  logx::info("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}

/**
 * Execute task on a real robot
 */
std::shared_ptr<oscar::task_execution::TaskManager> createTaskManager(ros::NodeHandle& nh)
{
  using namespace oscar::task_execution;
  using namespace oscar::task_demo;

  auto manager = std::make_shared<TaskManager>(2);

  // Robot
  auto joint_position_controller = std::make_shared<MtcExecuteTaskSolution>(ROS_CONTROLLER::JOINT_POSITION_CONTROLLER,
                                                                            ROS_SERVER::MTC_ACTION_SERVER);
  auto start_force_controller_pipette = std::make_shared<fzi_cartesian_controllers::StartForceController>(
      nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);
  auto send_wrench_pipette =
      std::make_shared<fzi_cartesian_controllers::SendWrench>(nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);
  auto stop_force_controller_pipette = std::make_shared<fzi_cartesian_controllers::StopForceController>(
      ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE);

  auto start_force_controller_gripper = std::make_shared<fzi_cartesian_controllers::StartForceController>(
      nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER);
  auto send_wrench_gripper =
      std::make_shared<fzi_cartesian_controllers::SendWrench>(nh, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER);
  auto stop_force_controller_gripper = std::make_shared<fzi_cartesian_controllers::StopForceController>(
      ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_GRIPPER);

  auto move_to_end_solution =
      std::make_shared<move_to_solution::MoveToEndTrajectory>(manager, CONTROLLER_ID::JOINT_POSITION_CONTROLLER);

  geometry_msgs::InertiaStamped current_inertia;
  current_inertia.header.frame_id = "ur_tool0";
  current_inertia.inertia.m = 2.45;  // Added 100 grams to theoretical mass: 2.35729
  current_inertia.inertia.com.x = -0.0292785;
  current_inertia.inertia.com.y = -0.00277538;
  current_inertia.inertia.com.z = 0.0922715;

  auto ur_set_payload = std::make_shared<ur_robot_controllers::SetPayload>(
      nh, ROS_SERVER::ROBOT_SET_PAYLOAD_SERVICE_SERVER, current_inertia);

  ur_set_io = std::make_shared<ur_robot_controllers::SetIO>(nh, ROS_SERVER::ROBOT_SET_IO_SERVICE_SERVER);

  // Tools
  auto gripper_controller = std::make_shared<RobotiqGripper2f140>(ROS_SERVER::GRIPPER_ACTION_SERVER);
  auto fts_controller = std::make_shared<RobotiqSensorFT300>(nh, ROS_SERVER::FTS_SERVICE_SERVER);
  auto pipette_controller = std::make_shared<UdeSPipetteP200>(ROS_SERVER::PIPETTE_ACTION_SERVER);

  // Feedback
  auto start_cartesian_feedback =
      std::make_shared<cartesian_feedback::StartFeedback>(nh, "/task_space_feedback_server/start_feedback");
  auto stop_cartesian_feedback =
      std::make_shared<cartesian_feedback::StopFeedback>(nh, "/task_space_feedback_server/stop_feedback");
  auto goal_cartesian_feedback =
      std::make_shared<cartesian_feedback::SendGoal>(nh, "/task_space_feedback_server/get_pose_feedback",
                                                     "/task_space_feedback_server/get_twist_feedback",
                                                     "/task_space_feedback_server/get_wrench_feedback");
  // Miscellaneous
  auto timeout = std::make_shared<timeout::Timeout>();
  auto pause = std::make_shared<pause::Pause>();

  // Add controllers
  manager->addController(CONTROLLER_ID::JOINT_POSITION_CONTROLLER, joint_position_controller);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_START, start_force_controller_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP, stop_force_controller_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH, send_wrench_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_START, start_force_controller_gripper);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_STOP, stop_force_controller_gripper);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_SEND_WRENCH, send_wrench_gripper);
  manager->addController(CONTROLLER_ID::MOVE_TO_SOLUTION_END_TRAJECTORY, move_to_end_solution);
  manager->addController(CONTROLLER_ID::ROBOT_SET_PAYLOAD, ur_set_payload);
  manager->addController(CONTROLLER_ID::ROBOT_SET_IO, ur_set_io);
  manager->addController(CONTROLLER_ID::GRIPPER_SEND_COMMAND, gripper_controller);
  manager->addController(CONTROLLER_ID::FTS_SEND_COMMAND, fts_controller);
  manager->addController(CONTROLLER_ID::PIPETTE_SEND_COMMAND, pipette_controller);

  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_START, start_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP, stop_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_SEND_GOAL, goal_cartesian_feedback);

  manager->addController(CONTROLLER_ID::TIMEOUT, timeout);
  manager->addController(CONTROLLER_ID::PAUSE, pause);

  return manager;

  // auto callbacks = manager->generateCallbacks(task);

  // // run task
  // manager->execute(callbacks);
}

void buildObjects(sodf::ObjectMap& object_map, std::vector<moveit_msgs::CollisionObject>& collision_objects,
                  const oscar::task_demo::RobotProfile& robot_profile)
{
  using namespace oscar::task_builder;

  // Tabletop
  sodf::ObjectPtr newport_tabletop;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
    newport_tabletop = createNewportOpticalTableVH3660("newport_tabletop", tf);
    object_map.emplace(newport_tabletop->id(), newport_tabletop);

    sodfToMoveit(newport_tabletop, object_map, collision_objects);
  }

  // Thermocycler Adapter
  sodf::ObjectPtr thermocycler_adapter;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    thermocycler_adapter = createBioradThermocyclerT100Adapter("thermocycler_adapter", tf);

    // constraint on 2 points
    auto frame =
        sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/V8/from"),
                                          newport_tabletop->displayInRootEigen("insert/T12/from"),
                                          thermocycler_adapter->displayInRootEigen("insert/fit1/into"),
                                          thermocycler_adapter->displayInRootEigen("insert/fit4/into"), 1.0e-03);

    thermocycler_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.emplace(thermocycler_adapter->id(), thermocycler_adapter);
    sodfToMoveit(thermocycler_adapter, object_map, collision_objects);
  }

  // Thermocycler
  sodf::ObjectPtr thermocycler;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "thermocycler_adapter/insert/thermocycler/from");

    thermocycler = createBioradThermocyclerT100("thermocycler", tf, ThermocyclerState::CLOSED);
    object_map.emplace(thermocycler->id(), thermocycler);

    sodfToMoveit(thermocycler, object_map, collision_objects);

    // Set touchscreen to incubate state
    auto touchscreen = thermocycler->getElement<sodf::elements::Touchscreen>("touchscreen/center");
    if (!touchscreen)
      throw std::runtime_error("Cannot find element touchscreen/center");

    sodf::behavior::State state = oscar::task_builder::HMIStates::run;  //

    touchscreen->setCurrentState(state);
  }

  // PCR
  sodf::ObjectPtr pcr;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0.0095, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "", "thermocycler/insert/pcr/from");

    pcr = createGilsonPcrPlate96SemiSkirted250("pcr", tf);
    object_map.emplace(pcr->id(), pcr);
    sodfToMoveit(pcr, object_map, collision_objects);
    pcr->addParent(thermocycler);
    thermocycler->addChildren(pcr);

    // Primer_F
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/E1");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 50.0e-06;
      double si_volume = volume * 0.001;
      container->addVolume(si_volume);
    }

    // Primer_R
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/F1");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 50.0e-06;
      double si_volume = volume * 0.001;
      container->addVolume(si_volume);
    }
    // Water
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/E5");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 100.0e-06;
      double si_volume = volume * 0.001;
      container->addVolume(si_volume);
    }
  }

  // PCR LID
  sodf::ObjectPtr pcr_lid;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0.00475, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "", "pcr/insert/top/from");

    pcr_lid = createBioradArchedPCRLid96(
        "pcr_lid", tf, "package://oscar_description/meshes/biorad/arched_pcr_lid_96_well/collision/4k.stl");
    object_map.emplace(pcr_lid->id(), pcr_lid);
    sodfToMoveit(pcr_lid, object_map, collision_objects);
    pcr_lid->addParent(pcr);
    pcr->addChildren(pcr_lid);
  }

  // Tip Rack Adapter
  sodf::ObjectPtr tip_rack_adapter;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    tip_rack_adapter = createTipRackAdapter200("tip_rack_adapter", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/GG8/from"),
                                                   newport_tabletop->displayInRootEigen("insert/GG12/from"),
                                                   tip_rack_adapter->displayInRootEigen("insert/fit1/into"),
                                                   tip_rack_adapter->displayInRootEigen("insert/fit2/into"), 1.0e-03);

    tip_rack_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.emplace(tip_rack_adapter->id(), tip_rack_adapter);
    sodfToMoveit(tip_rack_adapter, object_map, collision_objects);
  }

  // Tip Rack
  sodf::ObjectPtr tip_rack;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "tip_rack_adapter/insert/rack/from");

    tip_rack = createSarstedtTipRack200("tip_rack", tf);
    object_map.emplace(tip_rack->id(), tip_rack);
    sodfToMoveit(tip_rack, object_map, collision_objects);
    tip_rack->addParent(tip_rack_adapter);
    tip_rack_adapter->addChildren(tip_rack);
  }

  // Tip 96x
  {
    char row_name = 'A';
    for (std::size_t row = 1; row < 9; ++row)
    {
      for (std::size_t col = 1; col < 13; ++col)
      {
        std::string tag = row_name + std::to_string(col);

        KDL::Frame frame;
        frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
        frame.p = KDL::Vector(0.03375, 0, 0);

        // Eigen::Isometry3d eig(Eigen::Quaterniond(0.7071068, 0, -0.7071068, 0));
        // eig.translate(Eigen::Vector3d(0.03375, 0, 0));

        auto tf = sodf::geometry::Transform(frame, "", "tip_rack/insert/tip/" + tag + "/from");

        auto object = createSarstedtTip200("tip_" + tag, tf);
        object_map.emplace(object->id(), object);
        sodfToMoveit(object, object_map, collision_objects);

        object->addParent(tip_rack);
        tip_rack->addChildren(object);
      }
      row_name++;
    }
  }

  // Tip Bin
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, 0, 0);
    frame.p = KDL::Vector(-9.5 * 0.0254, 22.5 * 0.0254 + 0.096, 0.0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");

    auto object = std::make_shared<sodf::Object>("tip_bin", tf);
    // Element -> Mesh
    {
      KDL::Frame frame;

      auto tf = sodf::geometry::Transform(frame, "mesh", "root");
      std::string url = "package://oscar_description/meshes/empty.stl";

      auto element = std::make_unique<sodf::elements::Mesh>(tf, url);

      if (!object->addElement("mesh", std::move(element)))
        return;
    }
    // Element -> Transform
    {
      KDL::Frame frame;
      frame.M = KDL::Rotation::RPY(0.0, M_PI / 3.0, M_PI_2);
      frame.p = KDL::Vector(0, 0, 0.052);

      auto tf = sodf::geometry::Transform(frame, "top", "root");
      std::string element_id = tf.frameId();

      auto element = std::make_unique<sodf::elements::Transform>(tf);

      if (!object->addElement(element_id, std::move(element)))
        return;
    }
    // Element -> Insertion
    {
      KDL::Frame frame;
      frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

      auto tf = sodf::geometry::Transform(frame, "container", "root");
      std::string element_id = tf.frameId();

      std::vector<sodf::geometry::BaseVolumePtr> shape;
      shape.emplace_back(std::make_shared<sodf::geometry::RectangularPrismVolume>(0.1, 0.1, 0.4));

      auto element = std::make_unique<sodf::elements::Container>(shape, tf);

      if (!object->addElement(element_id, std::move(element)))
        return;
    }
    object->init();

    object_map.emplace(object->id(), object);
    sodfToMoveit(object, object_map, collision_objects);
  }

  // Stylus Adapter
  sodf::ObjectPtr stylus_adapter;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    stylus_adapter = createUdeSStylusAdapter("stylus_adapter", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/LL22/from"),
                                                   newport_tabletop->displayInRootEigen("insert/JJ24/from"),
                                                   stylus_adapter->displayInRootEigen("insert/fit1/into"),
                                                   stylus_adapter->displayInRootEigen("insert/fit4/into"), 1.0e-03);

    stylus_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.insert({ stylus_adapter->id(), stylus_adapter });
    sodfToMoveit(stylus_adapter, object_map, collision_objects);
  }

  // Stylus
  sodf::ObjectPtr stylus;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "stylus/insert/tip/into", "stylus_adapter/insert/stylus/tip/from");

    stylus = createUdeSStylus("stylus", tf);
    object_map.insert({ stylus->id(), stylus });
    sodfToMoveit(stylus, object_map, collision_objects);
    stylus->addParent(stylus_adapter);
    stylus_adapter->addChildren(stylus);
  }

  // Tube Rack Adapter
  sodf::ObjectPtr tube_rack_adapter;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    tube_rack_adapter = createUdeSAluminumTubeRackAdapter("tube_rack_adapter", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/KK6/from"),
                                                   newport_tabletop->displayInRootEigen("insert/MM14/from"),
                                                   tube_rack_adapter->displayInRootEigen("insert/fit1/into"),
                                                   tube_rack_adapter->displayInRootEigen("insert/fit4/into"), 1.0e-03);

    tube_rack_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.emplace(tube_rack_adapter->id(), tube_rack_adapter);
    sodfToMoveit(tube_rack_adapter, object_map, collision_objects);
  }

  // Tube Rack
  sodf::ObjectPtr tube_rack;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    tube_rack = createUdeSAluminumTubeRack("tube_rack", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(tube_rack_adapter->displayInRootEigen("insert/tube-rack/fit1/from"),
                                                   tube_rack_adapter->displayInRootEigen("insert/tube-rack/fit4/from"),
                                                   tube_rack->displayInRootEigen("insert/fit1/into"),
                                                   tube_rack->displayInRootEigen("insert/fit4/into"), 1.0e-03);

    tube_rack->setTransform(sodf::geometry::Transform(frame, "", "tube_rack_adapter"));

    tube_rack->addParent(tube_rack_adapter);
    tube_rack_adapter->addChildren(tube_rack);

    // convert to a MoveIt collision object
    object_map.emplace(tube_rack->id(), tube_rack);
    sodfToMoveit(tube_rack, object_map, collision_objects);
  }

  // Tube 2xMix
  sodf::ObjectPtr tube_2xmix;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(-M_PI_2 - M_PI_4, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_2xmix/insert/into", "tube_rack/container/E1");

    tube_2xmix = createAxygenMicroTube1p7mL("tube_2xmix", tf);
    object_map.insert({ tube_2xmix->id(), tube_2xmix });
    sodfToMoveit(tube_2xmix, object_map, collision_objects);

    // Add 500uL
    auto container = tube_2xmix->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 100.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube sld
  sodf::ObjectPtr tube_sld;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(-M_PI_2 - M_PI_4, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_sld/insert/into", "tube_rack/container/C1");

    tube_sld = createAxygenMicroTube1p7mL("tube_sld", tf);
    object_map.insert({ tube_sld->id(), tube_sld });
    sodfToMoveit(tube_sld, object_map, collision_objects);

    // Add 500uL
    auto container = tube_sld->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 500.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube ladder
  sodf::ObjectPtr tube_ladder;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(-M_PI_2 - M_PI_4, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_ladder/insert/into", "tube_rack/container/A1");

    tube_ladder = createAxygenMicroTube1p7mL("tube_ladder", tf);
    object_map.insert({ tube_ladder->id(), tube_ladder });
    sodfToMoveit(tube_ladder, object_map, collision_objects);

    // Add 500uL
    auto container = tube_ladder->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 100.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }
  // Tube water
  // sodf::ObjectPtr tube_water;
  // {
  //   KDL::Frame frame;
  //   frame.M = KDL::Rotation::RPY(-M_PI_2 - M_PI_4, 0, 0);

  //   auto tf = sodf::geometry::Transform(frame, "tube_water/insert/into", "tube_rack/container/A1");

  //   tube_water = createAxygenMicroTube1p7mL("tube_water", tf);
  //   object_map.insert({ tube_water->id(), tube_water });
  //   sodfToMoveit(tube_water, object_map, collision_objects);

  //   // Add 500uL
  //   auto container = tube_water->getElement<sodf::elements::Container>("container");
  //   if (!container)
  //     throw std::runtime_error("Cannot find element ");

  //   double volume = 100.0e-06;

  //   double si_volume = volume * 0.001;
  //   container->addVolume(si_volume);
  // }

  // Electrophoresis
  sodf::ObjectPtr electrophoresis;
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(-0.3429, -0.1524 - 0.0254, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
    electrophoresis = createBioradMiniSubCellGT("electrophoresis", tf);
    object_map.emplace(electrophoresis->id(), electrophoresis);

    sodfToMoveit(electrophoresis, object_map, collision_objects);
  }

  // Petri Dish Lid Adapter
  sodf::ObjectPtr petri_lid_adapter;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    petri_lid_adapter = createSarstedtPetriDishLidAdapter("petri_lid_adapter", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/PP17/from"),
                                                   newport_tabletop->displayInRootEigen("insert/MM20/from"),
                                                   petri_lid_adapter->displayInRootEigen("insert/fit1/into"),
                                                   petri_lid_adapter->displayInRootEigen("insert/fit4/into"), 1.0e-03);

    petri_lid_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.emplace(petri_lid_adapter->id(), petri_lid_adapter);
    sodfToMoveit(petri_lid_adapter, object_map, collision_objects);
  }

  // Backlight Module Base
  sodf::ObjectPtr backlight_base;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "");
    backlight_base = createUdeSBacklightModuleBase("backlight_base", tf);

    // constraint on 2 points
    auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/II19/from"),
                                                   newport_tabletop->displayInRootEigen("insert/EE17/from"),
                                                   backlight_base->displayInRootEigen("insert/fit2/into"),
                                                   backlight_base->displayInRootEigen("insert/fit3/into"), 1.0e-03);

    backlight_base->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

    // convert to a MoveIt collision object
    object_map.emplace(backlight_base->id(), backlight_base);
    sodfToMoveit(backlight_base, object_map, collision_objects);
  }

  // Backlight Module Cover
  sodf::ObjectPtr backlight_cover;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "backlight_cover/insert/base/into", "backlight_base/insert/cover/from");

    backlight_cover = createUdeSBacklightModuleCover("backlight_cover", tf);
    object_map.emplace(backlight_cover->id(), backlight_cover);
    sodfToMoveit(backlight_cover, object_map, collision_objects);
  }

  // Petri Dish
  sodf::ObjectPtr petri;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "petri/insert/base/into", "backlight_cover/insert/petri/from");

    petri = createSarstedtPetriDish82p1473("petri", tf);
    object_map.emplace(petri->id(), petri);
    sodfToMoveit(petri, object_map, collision_objects);

    // Add 20 mL of Agar
    auto container = petri->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 20.0e-03;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Petri Dish Lid
  sodf::ObjectPtr petri_lid;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "petri_lid/insert/into", "petri/insert/lid/from");

    petri_lid = createSarstedtPetriDishLid82p1473("petri_lid", tf);
    object_map.emplace(petri_lid->id(), petri_lid);
    sodfToMoveit(petri_lid, object_map, collision_objects);
  }

  petri->addChildren(petri_lid);
  petri_lid->addParent(petri);

  // constexpr char PIPETTE_TCP_LINK[] = "pipette_tcp";
  // constexpr char GRIPPER_TCP_LINK[] = "robotiq_2f140_tcp";

  // fake robot
  sodf::ObjectPtr robot;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", "robot");
    robot = std::make_shared<sodf::Object>("robot", tf);

    robot->init();
    object_map.emplace(robot->id(), robot);
  }

  // fake eef pipette
  sodf::ObjectPtr eef_pipette;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", oscar::task_demo::ROBOT_LINK::PIPETTE_TCP_LINK);
    eef_pipette = std::make_shared<sodf::Object>(oscar::task_demo::ROBOT_LINK::PIPETTE_TCP_LINK, tf);

    eef_pipette->init();
    object_map.emplace(eef_pipette->id(), eef_pipette);
  }

  // fake eef gripper
  sodf::ObjectPtr eef_gripper;
  {
    auto tf = sodf::geometry::Transform(KDL::Frame(), "", oscar::task_demo::ROBOT_LINK::GRIPPER_TCP_LINK);
    eef_gripper = std::make_shared<sodf::Object>(oscar::task_demo::ROBOT_LINK::GRIPPER_TCP_LINK, tf);

    eef_gripper->init();
    object_map.emplace(eef_gripper->id(), eef_gripper);
  }

  sodf::reparent(eef_pipette, robot);
  sodf::reparent(eef_gripper, robot);
}
