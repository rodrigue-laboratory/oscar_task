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

#include <moveit_benchmark_suite/utils.h>

#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/current_state.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/fixed_state.h>
#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/noop.h>

#include <mimik/task_builder/system/grasp.h>
#include <mimik/task_builder/system/insert.h>
#include <mimik/task_builder/system/aspirate_liquid.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/robot/cartesian_feedback.h>
#include <mimik/task_builder/tool/biorad_thermocycler_t100.h>

#include <mimik/task_builder/sodf/stylus.h>
#include <mimik/task_builder/sodf/pcr.h>
#include <mimik/task_builder/sodf/thermocycler.h>
#include <mimik/task_builder/sodf/tip.h>
#include <mimik/task_builder/sodf/sodf_to_moveit.h>
#include <mimik/task_builder/tool/mimik_pipette_p200.h>

#include <sodf/geometry/transform.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/container.h>
#include <sodf/conversion.h>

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
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_START, start_force_controller_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_STOP, stop_force_controller_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_PIPETTE_SEND_WRENCH, send_wrench_pipette);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_START, start_force_controller_gripper);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_STOP, stop_force_controller_gripper);
  manager->addController(CONTROLLER_ID::CARTESIAN_FORCE_CONTROLLER_GRIPPER_SEND_WRENCH, send_wrench_gripper);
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

void buildObjects(sodf::ObjectMap& object_map, std::vector<moveit_msgs::CollisionObject>& collision_objects)
{
  using namespace mimik::task_builder;

  // Thermocycler
  sodf::ObjectPtr thermocycler;
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(0.1129, 0.2921, 0);
    // frame.p = KDL::Vector(0.1129, 0.2667, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
    thermocycler = createBioradThermocyclerT100("thermocycler", tf);
    object_map.emplace(thermocycler->id(), thermocycler);

    sodfToMoveit(thermocycler, object_map, collision_objects);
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
  }

  // PCR LID
  sodf::ObjectPtr pcr_lid;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0.00475, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "", "pcr/insert/top/from");

    pcr_lid = createBioradArchedPCRLid96(
        "pcr_lid", tf, "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/4k.stl");
    object_map.emplace(pcr_lid->id(), pcr_lid);
    sodfToMoveit(pcr_lid, object_map, collision_objects);
    pcr_lid->addParent(pcr);
    pcr->addChildren(pcr_lid);
  }

  // Tip Rack Adapter
  sodf::ObjectPtr tip_rack_adapter;
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(-0.1905, 0.2921, 0);
    // frame.p = KDL::Vector(-0.2413, 0.2413, 0);
    // frame.p = KDL::Vector(-0.2413, 0.1143, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");

    tip_rack_adapter = createTipRackAdapter200("tip_rack_adapter", tf);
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

  // // Tip 96x
  // {
  //   char row_name = 'A';
  //   for (std::size_t row = 1; row < 9; ++row)
  //   {
  //     for (std::size_t col = 1; col < 13; ++col)
  //     {
  //       std::string tag = row_name + std::to_string(col);

  //       KDL::Frame frame;
  //       frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
  //       frame.p = KDL::Vector(0.03375, 0, 0);

  //       // Eigen::Isometry3d eig(Eigen::Quaterniond(0.7071068, 0, -0.7071068, 0));
  //       // eig.translate(Eigen::Vector3d(0.03375, 0, 0));

  //       auto tf = sodf::geometry::Transform(frame, "", "tip_rack/insert/tip/" + tag + "/from");

  //       auto object = createSarstedtTip200("tip_" + tag, tf);
  //       object_map.emplace(object->id(), object);
  //       sodfToMoveit(object, object_map, collision_objects);

  //       object->addParent(tip_rack);
  //       tip_rack->addChildren(object);
  //     }
  //     row_name++;
  //   }
  // }

  // Tip Bin
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);
    frame.p = KDL::Vector(-0.1, 0.3937, 0.11);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");

    auto object = std::make_shared<sodf::Object>("tip_bin", tf);
    // Element -> Mesh
    {
      KDL::Frame frame;

      auto tf = sodf::geometry::Transform(frame, "mesh", "root");
      std::string url = "package://mimik_description/meshes/empty.stl";

      auto element = std::make_unique<sodf::elements::Mesh>(tf, url);

      if (!object->addElement("mesh", std::move(element)))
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
    KDL::Frame frame;
    frame.p = KDL::Vector(-0.2921, -0.0127, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");

    stylus_adapter = createUdeSStylusAdapter("stylus_adapter", tf);
    object_map.insert({ stylus_adapter->id(), stylus_adapter });
    sodfToMoveit(stylus_adapter, object_map, collision_objects);
  }

  // Stylus
  sodf::ObjectPtr stylus;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "stylus_adapter/insert/stylus/tip/from");

    stylus = createUdeSStylus("stylus", tf);
    object_map.insert({ stylus->id(), stylus });
    sodfToMoveit(stylus, object_map, collision_objects);
    stylus->addParent(stylus_adapter);
    stylus_adapter->addChildren(stylus);
  }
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

  sodf::ObjectMap sodf_map;
  std::vector<moveit_msgs::CollisionObject> collision_objects;
  buildObjects(sodf_map, collision_objects);

  // Construct Task
  // --------------
  Task t;
  t.stages()->setName("Dispense liquid into well");

  t.loadRobotModel();
  t.setProperty("group", MOVEIT_PLANNING::PIPETTE_GROUP);
  t.setProperty("eef", MOVEIT_PLANNING::PIPETTE_EEF);

  moveit::task_constructor::Stage* monitoring_stage_ptr;
  auto planning_scene = std::make_shared<planning_scene::PlanningScene>(t.getRobotModel());
  auto& state = planning_scene->getCurrentStateNonConst();
  std::map<std::string, double> start_joint_constraint = {
    { "ur3_elbow_joint", 1.3243558 },     { "ur3_shoulder_lift_joint", -1.4725343 },
    { "ur3_shoulder_pan_joint", 0.45 },   { "ur3_wrist_1_joint", 4.13503406 },
    { "ur3_wrist_2_joint", -1.87919601 }, { "ur3_wrist_3_joint", -1.2394979635821741 }
  };

  // std::map<std::string, double> start_joint_constraint = { { "ur3_elbow_joint", 1.3047313690185547 },
  //                                                          { "ur3_shoulder_lift_joint", -1.2794840971576136 },
  //                                                          {
  //                                                              "ur3_shoulder_pan_joint",
  //                                                              0.34411317110061646,
  //                                                          },
  //                                                          {
  //                                                              "ur3_wrist_1_joint",
  //                                                              3.9373087882995605,
  //                                                          },
  //                                                          {
  //                                                              "ur3_wrist_2_joint",
  //                                                              -1.8290942350970667,
  //                                                          },
  //                                                          { "ur3_wrist_3_joint", -4.463329736386434 } };

  if (simulation)
  {
    // Fixed state
    {
      for (const auto& position : start_joint_constraint)
        state.setJointPositions(position.first, &position.second);

      for (const auto& object : collision_objects)
      {
        if (!planning_scene->processCollisionObjectMsg(object))
        {
          ROS_ERROR_STREAM("Cannot process collision object " << object.id);
          return 0;
        }
      }

      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(planning_scene);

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

      for (const auto& object : collision_objects)
        stage->addObject(object);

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

  auto pilz_planner_circ =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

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
  const MimikPipetteP200ControllerID pipette_id{ .send_command = CONTROLLER_ID::PIPETTE_SEND_COMMAND };

  const RobotiqGripper2f140ID gripper_id{ .send_command = CONTROLLER_ID::GRIPPER_SEND_COMMAND };
  const RobotSetPayloadID robot_set_payload_id{ .send_command = CONTROLLER_ID::ROBOT_SET_PAYLOAD };

  InsertTipToPipette insert_tip(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::BASE_LINK,
                                state, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE, joint_position_id,
                                force_controller_pipette_id, ft_sensor_id, feedback_id, move_to_solution_id);

  AspirateLiquid aspirate_liquid(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::BASE_LINK,
                                 ROBOT_LINK::PIPETTE_TCP_LINK, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE,
                                 joint_position_id, force_controller_pipette_id, ft_sensor_id, pipette_id, feedback_id,
                                 move_to_solution_id);

  EjectTipToBin eject_tip(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::PIPETTE_TCP_LINK,
                          joint_position_id, pipette_id);

  GraspObjectFromGripper grasp_object(MOVEIT_PLANNING::GRIPPER_GROUP, MOVEIT_PLANNING::GRIPPER_EEF, joint_position_id,
                                      gripper_id, robot_set_payload_id);

  UngraspObjectFromGripper ungrasp_release_object(MOVEIT_PLANNING::GRIPPER_GROUP,                      //
                                                  MOVEIT_PLANNING::GRIPPER_EEF,                        //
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

  std::vector<std::string> tip_tag{
    "C1", "C2", "C3", "C4",  "C5",  "C6",  "C7", "C8", "C9", "C10", "C11", "C12", "D1", "D2", "D3", "D4",  "D5",  "D6",
    "D7", "D8", "D9", "D10", "D11", "D12", "E1", "E2", "E3", "E4",  "E5",  "E6",  "E7", "E8", "E9", "E10", "E11", "E12",
    "F1", "F2", "F3", "F4",  "F5",  "F6",  "F7", "F8", "F9", "F10", "F11", "F12", "G1", "G2", "G3", "G4",  "G5",  "G6",
    "G7", "G8", "G9", "G10", "G11", "G12", "H1", "H2", "H3", "H4",  "H5",  "H6",  "H7", "H8", "H9", "H10", "H11", "H12",
  };
  // std::vector<std::string> tip_tag{ "C1" };

  // std::vector<std::string> object_id{ "C1", "C2" };

  {
    auto stage = cartesian_feedback::stopFeedback("stop cartesian feedback", feedback_id.stop);
    t.add(std::move(stage));
  }
  {
    auto stage = pipette_p200::ejectTip("eject tip", pipette_id.send_command, 0.01);
    t.add(std::move(stage));
  }

  {
    auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();
    joint_interpolation->setMaxVelocityScalingFactor(0.1);
    joint_interpolation->setMaxAccelerationScalingFactor(0.25);

    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to start state", joint_interpolation);

    // Set controller id to the post controller id

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);

    stage->setGoal(start_joint_constraint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);

    t.add(std::move(stage));
  }

  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.08;
    double retreat = 0.08;

    double grasp_speed = 0.25;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t.stages(),           //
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

  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "stylus_adapter/insert/stylus/tip/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 20;
    double error_scaling = 0.2;

    ungrasp_release_object.setupInContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          Eigen::Isometry3d::Identity(),  //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat,                        //
                                          target_force,                   //
                                          error_scaling);                 //
  }

  {
    biorad::thermocycler_t100::openLid(*t.stages(),                     //
                                       MOVEIT_PLANNING::GRIPPER_GROUP,  //
                                       ROBOT_LINK::GRIPPER_TCP_LINK,    //
                                       pilz_planner_lin,                //
                                       pilz_planner_circ,               //
                                       joint_position_id,               //
                                       gripper_id,                      //
                                       sodf_map,                        //
                                       "thermocycler");                 //
  }

  {
    biorad::thermocycler_t100::closeLid(*t.stages(),                     //
                                        MOVEIT_PLANNING::GRIPPER_GROUP,  //
                                        MOVEIT_PLANNING::GRIPPER_EEF,    //
                                        ROBOT_LINK::GRIPPER_TCP_LINK,    //
                                        pilz_planner_lin,                //
                                        joint_position_id,               //
                                        gripper_id,                      //
                                        sodf_map,                        //
                                        "thermocycler");                 //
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
