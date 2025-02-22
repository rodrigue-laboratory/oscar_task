/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2024, Captain Yoshi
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
   Desc: Beta protocol: Cleanup, Gibson assembly and transformation of the plasmids into competent E. coli, plating of the cells.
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

#include <mimik/task_builder/pause.h>
#include <mimik/task_builder/timeout.h>
#include <mimik/task_builder/property_names.h>
#include <mimik/task_builder/system/spread.h>
#include <mimik/task_builder/system/push_button.h>
#include <mimik/task_builder/system/grasp.h>
#include <mimik/task_builder/system/insert.h>
#include <mimik/task_builder/system/aspirate_liquid.h>
#include <mimik/task_builder/system/forward_pipette_sequence.h>
#include <mimik/task_builder/system/utilities.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>
#include <mimik/task_builder/robot/cartesian_feedback.h>
#include <mimik/task_builder/robot/ur_robot_controllers.h>
#include <mimik/task_builder/tool/biorad_thermocycler_t100.h>

#include <mimik/task_builder/sodf/petri.h>
#include <mimik/task_builder/sodf/reservoir.h>
#include <mimik/task_builder/sodf/spreader.h>
#include <mimik/task_builder/sodf/newport.h>
#include <mimik/task_builder/sodf/tube.h>
#include <mimik/task_builder/sodf/stylus.h>
#include <mimik/task_builder/sodf/pcr.h>
#include <mimik/task_builder/sodf/thermocycler.h>
#include <mimik/task_builder/sodf/tip.h>
#include <mimik/task_builder/sodf/sodf_to_moveit.h>
#include <mimik/task_builder/sodf/electrophoresis.h>
#include <mimik/task_builder/tool/mimik_pipette_p200.h>

#include <moveit/task_constructor/stages/move_relative.h>

#include <sodf/geometry/transform.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/container.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/transform.h>
#include <sodf/conversion.h>
#include <sodf/geometry/utilities.h>

#include <mimik/task_execution/pause.h>
#include <mimik/task_execution/task_manager.h>
#include <mimik/task_execution/timeout.h>
#include <mimik/task_execution/robot/mtc_execute_task_solution.h>
#include <mimik/task_execution/robot/fzi_cartesian_controllers.h>
#include <mimik/task_execution/robot/move_to_solution.h>
#include <mimik/task_execution/robot/cartesian_feedback.h>
#include <mimik/task_execution/robot/ur_robot_controllers.h>
#include <mimik/task_execution/tool/robotiq_gripper_2f140.h>
#include <mimik/task_execution/tool/robotiq_sensor_ft300.h>
#include <mimik/task_execution/tool/mimik_pipette_p200.h>

#include <mimik/task_demo/constants.h>

#include <moveit_msgs/GetPlanningScene.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";

constexpr std::size_t SHAKEOFF_BACK_AND_FORTH = 30;  // to dry out ethanol 70 from the preader

/**
 * Execute task on a real robot
 */
std::shared_ptr<mimik::task_execution::TaskManager> createTaskManager(ros::NodeHandle& nh)
{
  using namespace mimik::task_execution;
  using namespace mimik::task_demo;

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
  current_inertia.header.frame_id = "ur3_tool0";
  current_inertia.inertia.m = 2.45;  // Added 100 grams to theoretical mass: 2.35729
  current_inertia.inertia.com.x = -0.0292785;
  current_inertia.inertia.com.y = -0.00277538;
  current_inertia.inertia.com.z = 0.0922715;

  auto ur_set_payload = std::make_shared<ur_robot_controllers::SetPayload>(
      nh, ROS_SERVER::ROBOT_SET_PAYLOAD_SERVICE_SERVER, current_inertia);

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
  manager->addController(CONTROLLER_ID::GRIPPER_SEND_COMMAND, gripper_controller);
  manager->addController(CONTROLLER_ID::FTS_SEND_COMMAND, fts_controller);
  manager->addController(CONTROLLER_ID::PIPETTE_SEND_COMMAND, pipette_controller);

  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_START, start_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_STOP, stop_cartesian_feedback);
  manager->addController(CONTROLLER_ID::CARTESIAN_FEEDBACK_SEND_GOAL, goal_cartesian_feedback);

  manager->addController(CONTROLLER_ID::TIMEOUT, timeout);
  manager->addController(CONTROLLER_ID::PAUSE, pause);

  return manager;
}

void buildObjects(sodf::ObjectMap& object_map, std::vector<moveit_msgs::CollisionObject>& collision_objects)
{
  using namespace mimik::task_builder;

  // Tabletop
  sodf::ObjectPtr newport_tabletop;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
    newport_tabletop = createNewportOpticalTableVH3660("newport_tabletop", tf);
    object_map.emplace(newport_tabletop->id(), newport_tabletop);

    sodfToMoveit(newport_tabletop, object_map, collision_objects);
  }

  // // Thermocycler
  // sodf::ObjectPtr thermocycler;
  // {
  //   KDL::Frame frame;
  //   frame.p = KDL::Vector(0.1129 - 0.0508, 0.2921 + 0.0508, 0);
  //   // frame.p = KDL::Vector(0.1129, 0.2667, 0);

  //   auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
  //   thermocycler = createBioradThermocyclerT100("thermocycler", tf, ThermocyclerState::CLOSED);
  //   object_map.emplace(thermocycler->id(), thermocycler);

  //   sodfToMoveit(thermocycler, object_map, collision_objects);

  //   // Set touchscreen to incubate state
  //   auto touchscreen = thermocycler->getElement<sodf::elements::Touchscreen>("touchscreen/center");
  //   if (!touchscreen)
  //     throw std::runtime_error("Cannot find element touchscreen/center");

  //   sodf::behavior::State state = mimik::task_builder::HMIStates::run;  //

  //   touchscreen->setCurrentState(state);
  // }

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

    sodf::behavior::State state = mimik::task_builder::HMIStates::run;  //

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

    // Reaction 1
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/D1");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 7.0e-06;
      double si_volume = volume * 0.001;
      container->addVolume(si_volume);
    }

    // Reaction 2
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/E1");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 4.0e-06;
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
        "pcr_lid", tf, "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/4k.stl");
    object_map.emplace(pcr_lid->id(), pcr_lid);
    sodfToMoveit(pcr_lid, object_map, collision_objects);
    pcr_lid->addParent(pcr);
    pcr->addChildren(pcr_lid);
  }

  // Spreader Adapter
  sodf::ObjectPtr spreader_adapter;
  {
    KDL::Frame frame;
    // frame.M = KDL::Rotation::RPY(M_PI - M_PI_2, 0, 0);
    frame.M = KDL::Rotation::RPY(M_PI, 0, 0);

    auto tf =
        sodf::geometry::Transform(frame, "spreader_adapter/insert/fit1/into", "newport_tabletop/insert/RR18/from");

    spreader_adapter = createUdeSSpreaderAdapter("spreader_adapter", tf);
    object_map.emplace(spreader_adapter->id(), spreader_adapter);
    sodfToMoveit(spreader_adapter, object_map, collision_objects);
  }

  // Spreader
  sodf::ObjectPtr spreader;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "spreader/insert/handle/into", "spreader_adapter/insert/enclosure/from");

    spreader = createUdeSSpreader("spreader", tf);
    object_map.emplace(spreader->id(), spreader);
    sodfToMoveit(spreader, object_map, collision_objects);

    spreader->addParent(spreader_adapter);
    spreader_adapter->addChildren(spreader);
  }

  // Petri Dish Control Adapter
  sodf::ObjectPtr petri_control_adapter;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf =
        sodf::geometry::Transform(frame, "petri_control_adapter/insert/fit1/into", "newport_tabletop/insert/JJ31/from");

    petri_control_adapter = createSarstedtPetriDishAdapter("petri_control_adapter", tf);
    object_map.emplace(petri_control_adapter->id(), petri_control_adapter);
    sodfToMoveit(petri_control_adapter, object_map, collision_objects);
  }

  // Petri Dish Control
  sodf::ObjectPtr petri_control;
  {
    KDL::Frame frame;

    auto tf =
        sodf::geometry::Transform(frame, "petri_control/insert/base/into", "petri_control_adapter/insert/petri/from");

    petri_control = createSarstedtPetriDish82p1473("petri_control", tf);
    object_map.emplace(petri_control->id(), petri_control);
    sodfToMoveit(petri_control, object_map, collision_objects);

    // Add 20 mL of Agar
    auto container = petri_control->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element petri control");

    double volume = 20.0e-03;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Petri Dish Lid Control Adapter
  sodf::ObjectPtr petri_lid_control_adapter;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "petri_lid_control_adapter/insert/fit1/into",
                                        "newport_tabletop/insert/JJ36/from");

    petri_lid_control_adapter = createSarstedtPetriDishLidAdapter("petri_lid_control_adapter", tf);
    object_map.emplace(petri_lid_control_adapter->id(), petri_lid_control_adapter);
    sodfToMoveit(petri_lid_control_adapter, object_map, collision_objects);
  }

  // Petri Dish Lid Control
  sodf::ObjectPtr petri_lid_control;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "petri_lid_control/insert/into", "petri_control/insert/lid/from");

    petri_lid_control = createSarstedtPetriDishLid82p1473("petri_lid_control", tf);
    object_map.emplace(petri_lid_control->id(), petri_lid_control);
    sodfToMoveit(petri_lid_control, object_map, collision_objects);
  }

  // Petri Dish Transform Adapter
  sodf::ObjectPtr petri_transform_adapter;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "petri_transform_adapter/insert/fit1/into",
                                        "newport_tabletop/insert/OO31/from");

    petri_transform_adapter = createSarstedtPetriDishAdapter("petri_transform_adapter", tf);
    object_map.emplace(petri_transform_adapter->id(), petri_transform_adapter);
    sodfToMoveit(petri_transform_adapter, object_map, collision_objects);
  }

  // Petri Dish Transform
  sodf::ObjectPtr petri_transform;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "petri_transform/insert/base/into",
                                        "petri_transform_adapter/insert/petri/from");

    petri_transform = createSarstedtPetriDish82p1473("petri_transform", tf);
    object_map.emplace(petri_transform->id(), petri_transform);
    sodfToMoveit(petri_transform, object_map, collision_objects);

    // Add 20 mL of Agar
    auto container = petri_transform->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 20.0e-03;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Petri Dish Lid Transform Adapter
  sodf::ObjectPtr petri_lid_transform_adapter;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "petri_lid_transform_adapter/insert/fit1/into",
                                        "newport_tabletop/insert/OO36/from");

    petri_lid_transform_adapter = createSarstedtPetriDishLidAdapter("petri_lid_transform_adapter", tf);
    object_map.emplace(petri_lid_transform_adapter->id(), petri_lid_transform_adapter);
    sodfToMoveit(petri_lid_transform_adapter, object_map, collision_objects);
  }

  // Petri Dish Lid Transform
  sodf::ObjectPtr petri_lid_transform;
  {
    KDL::Frame frame;

    auto tf = sodf::geometry::Transform(frame, "petri_lid_transform/insert/into", "petri_transform/insert/lid/from");

    petri_lid_transform = createSarstedtPetriDishLid82p1473("petri_lid_transform", tf);
    object_map.emplace(petri_lid_transform->id(), petri_lid_transform);
    sodfToMoveit(petri_lid_transform, object_map, collision_objects);
  }

  petri_control->addParent(petri_control_adapter);
  petri_control->addChildren(petri_lid_control);
  petri_lid_control->addParent(petri_control);

  petri_transform->addParent(petri_transform_adapter);
  petri_transform->addChildren(petri_lid_transform);
  petri_lid_transform->addParent(petri_transform);

  // Reservoir
  sodf::ObjectPtr reservoir;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(M_PI_2, 0, 0);
    frame.p = KDL::Vector(0, 0.0254 / 2.0, 0);
    // frame.p = KDL::Vector(0, 0.0254/2.0, -0.013);

    auto tf = sodf::geometry::Transform(frame, "reservoir/insert/base/into", "newport_tabletop/insert/CC35/from");

    reservoir = createJVLABReagentReservoir50ml("reservoir", tf);
    object_map.emplace(reservoir->id(), reservoir);
    sodfToMoveit(reservoir, object_map, collision_objects);
  }

  // Tip Rack Adapter
  sodf::ObjectPtr tip_rack_adapter;
  {
    // KDL::Frame frame;
    // frame.p = KDL::Vector(-0.1905 - 0.0508, 0.2921 + 0.0508, 0);

    // frame.p = KDL::Vector(-0.2413, 0.2413, 0);
    // frame.p = KDL::Vector(-0.2413, 0.1143, 0);

    /* @brief Align and center vector CD with vector AB
     *
     * @param wTa transform from frame W to frame A
     * @param wTb transform from frame W to frame B
     * @param xTc transform from frame X to frame C
     * @param xTd transform from frame X to frame D
     * @param epsilon minimally acceptable threshold between ||AB|| and ||CD||
     *
     * @return transform betwwen W and X so that CD is aligned to AB and at the center
     *
     *   {W}
     *
     *        {B}
     *        /
     *       /
     *      /
     *     /
     *   {A}
     *          {C} -------- {D}  {X}
     */
    // Eigen::Isometry3d alignCenterFrames(const Eigen::Isometry3d& wTa, const Eigen::Isometry3d& wTb,
    //                                     const Eigen::Isometry3d& xTc, const Eigen::Isometry3d& xTd, double epsilon)
    KDL::Frame f;
    f.p = KDL::Vector(-0.1905 - 0.0508, 0.2921 + 0.0508, 0);

    auto tf = sodf::geometry::Transform(f, "", "newport_tabletop");

    tip_rack_adapter = createTipRackAdapter200("tip_rack_adapter", tf);
    object_map.emplace(tip_rack_adapter->id(), tip_rack_adapter);

    // auto frame = sodf::geometry::alignCenterFrames(newport_tabletop->displayInRootEigen("insert/GG8/from"),
    //                                                newport_tabletop->displayInRootEigen("insert/GG12/from"),
    //                                                tip_rack_adapter->displayInRootEigen("insert/fit1/into"),
    //                                                tip_rack_adapter->displayInRootEigen("insert/fit2/into"), 1.0e-03);

    // std::cout << "frame wrt newport tabletop\n" << frame.matrix() << std::endl;
    // std::cout << "GG8 wrt newport tabletop\n"
    //           << newport_tabletop->displayInRootEigen("insert/GG8/from").matrix() << std::endl;
    // std::cout << "GG12 wrt newport tabletop\n"
    //           << newport_tabletop->displayInRootEigen("insert/GG12/from").matrix() << std::endl;

    // std::cout << "Fit1 wrt adapter\n" << tip_rack_adapter->displayInRootEigen("insert/fit1/into").matrix() << std::endl;
    // std::cout << "Fit2 wrt adapter\n" << tip_rack_adapter->displayInRootEigen("insert/fit2/into").matrix() << std::endl;

    // tip_rack_adapter->setTransform(sodf::geometry::Transform(frame, "", "newport_tabletop"));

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
      std::string url = "package://mimik_description/meshes/empty.stl";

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
    KDL::Frame frame;
    // frame.p = KDL::Vector(-0.2921 - 0.0508, -0.0127 + 0.0508, 0);
    auto tf = sodf::geometry::Transform(frame, "stylus_adapter/insert/fit1/into", "newport_tabletop/insert/LL21/from");

    stylus_adapter = createUdeSStylusAdapter("stylus_adapter", tf);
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
    KDL::Frame frame;
    frame.p = KDL::Vector(-0.2413 - 0.0508 - 0.0254, 0.1143 + 0.0508, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");

    tube_rack_adapter = createUdeSAluminumTubeRackAdapter("tube_rack_adapter", tf);
    object_map.insert({ tube_rack_adapter->id(), tube_rack_adapter });
    sodfToMoveit(tube_rack_adapter, object_map, collision_objects);
  }

  // Tube Rack (4 Celcius)
  sodf::ObjectPtr tube_rack_frozen;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "tube_rack_adapter/insert/tube_rack/from");

    tube_rack_frozen = createUdeSAluminumTubeRack("tube_rack_frozen", tf);
    object_map.insert({ tube_rack_frozen->id(), tube_rack_frozen });
    sodfToMoveit(tube_rack_frozen, object_map, collision_objects);
  }

  // Tube Dpnl
  sodf::ObjectPtr tube_dpnl;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_dpnl/insert/into", "tube_rack_frozen/container/B1");

    tube_dpnl = createAxygenPCRTube200uL("tube_dpnl", tf);
    object_map.insert({ tube_dpnl->id(), tube_dpnl });
    sodfToMoveit(tube_dpnl, object_map, collision_objects);

    // Add 20uL
    auto container = tube_dpnl->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 10.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube 2xgibson
  sodf::ObjectPtr tube_2xgibson;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_2xgibson/insert/into", "tube_rack_frozen/container/A2");

    tube_2xgibson = createAxygenMicroTube1p7mL("tube_2xgibson", tf);
    object_map.insert({ tube_2xgibson->id(), tube_2xgibson });
    sodfToMoveit(tube_2xgibson, object_map, collision_objects);

    // Add 50uL
    auto container = tube_2xgibson->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 30.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube MM294
  sodf::ObjectPtr tube_MM294;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_MM294/insert/into", "tube_rack_frozen/container/A3");

    tube_MM294 = createAxygenMicroTube1p7mL("tube_MM294", tf);
    object_map.insert({ tube_MM294->id(), tube_MM294 });
    sodfToMoveit(tube_MM294, object_map, collision_objects);

    // Add 150uL
    auto container = tube_MM294->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 150.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube water
  sodf::ObjectPtr tube_water;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_water/insert/into", "tube_rack_frozen/container/A4");

    tube_water = createAxygenMicroTube1p7mL("tube_water", tf);
    object_map.insert({ tube_water->id(), tube_water });
    sodfToMoveit(tube_water, object_map, collision_objects);

    // Add 500uL
    auto container = tube_water->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 500.0e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube Rack (Room Temperature)
  sodf::ObjectPtr tube_rack;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop/insert/LL10/from");

    tube_rack = createUdeSAluminumTubeRack("tube_rack", tf);
    object_map.insert({ tube_rack->id(), tube_rack });
    sodfToMoveit(tube_rack, object_map, collision_objects);
  }

  // Tube LB
  sodf::ObjectPtr tube_LB;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_LB/insert/into", "tube_rack/container/A5");

    tube_LB = createAxygenMicroTube1p7mL("tube_LB", tf);
    object_map.insert({ tube_LB->id(), tube_LB });
    sodfToMoveit(tube_LB, object_map, collision_objects);

    // Add 150uL
    auto container = tube_LB->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 1.5e-03;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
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

  // Task Manager
  auto task_manager = createTaskManager(nh);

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
  auto initial_scene = std::make_shared<planning_scene::PlanningScene>(t.getRobotModel());
  auto initial_scene_const = std::const_pointer_cast<planning_scene::PlanningScene>(initial_scene);

  auto& state = initial_scene->getCurrentStateNonConst();
  // std::map<std::string, double> start_joint_constraint = {
  //   { "panda_joint1", 0.0 },     { "panda_joint2", -0.7752 }, { "panda_joint3", -0.3303 }, { "panda_joint4", -2.356
  //   }, { "panda_joint5", -0.9909 }, { "panda_joint6", 1.8245 },  { "panda_joint7", -1.7459 },
  // };
  std::map<std::string, double> start_joint_constraint = {
    { "panda_joint1", M_PI / 4.0 }, { "panda_joint2", -0.7752 }, { "panda_joint3", -0.3303 },
    { "panda_joint4", -2.356 },     { "panda_joint5", -0.9909 }, { "panda_joint6", 1.8245 },
    { "panda_joint7", 0 },
  };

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

      t.add(std::move(fixed_state));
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

      t.add(std::move(stage));
    }
  }

  else
  {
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

      t.add(std::move(fixed_state));

      // auto current_state = std::make_unique<stages::CurrentState>("current state");

      // t.add(std::move(current_state));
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

      t.add(std::move(stage));
    }

    {  // Add collision objects
      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("Add World");

      for (const auto& object : collision_objects)
        stage->addObject(object);

      t.add(std::move(stage));
    }
  }

  // Construct MTC Task
  // ------------------

  // auto pilz_planner_lin = std::make_shared<solvers::PipelinePlanner>("ompl");
  // pilz_planner_lin->setPlannerId("RRTConnect");
  // pilz_planner_lin->setTimeout(20.0);

  /** Struct defining linear and rotational precision */
  /*
    struct CartesianPrecision
  {
    double translational = 0.001;  //< max deviation in translation (meters)
    double rotational = 0.01;      //< max deviation in rotation (radians)
    double max_resolution = 1e-5;  //< max resolution for waypoints (fraction of total path)
  };
  */

  // Cartesian Precision for CartesianPath Solvers
  moveit::core::CartesianPrecision cprecision = {
    .translational = 0.001,  //< max deviation in translation (meters)
    .rotational = 0.01,      //< max deviation in rotation (radians)
    .max_resolution = 1e-5,  //< max resolution for waypoints (fraction of total path)
  };

  auto cartesian_path_twist = std::make_shared<solvers::CartesianPath>();
  cartesian_path_twist->setStepSize(moveit::core::MaxEEFStep(0.0, 0.02));
  cartesian_path_twist->setPrecision(cprecision);
  cartesian_path_twist->setProperty("max_velocity_scaling_factor", 0.5);
  cartesian_path_twist->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_lin = std::make_shared<solvers::CartesianPath>();
  pilz_planner_lin->setStepSize(moveit::core::MaxEEFStep(0.01, 0.0));
  pilz_planner_lin->setPrecision(cprecision);
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.5);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_circ =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

  auto planner_lin_spreader = std::make_shared<solvers::CartesianPath>();
  planner_lin_spreader->setStepSize(moveit::core::MaxEEFStep(0.01, 0.0));
  planner_lin_spreader->setPrecision(cprecision);
  planner_lin_spreader->setProperty("max_velocity_scaling_factor", 0.05);
  planner_lin_spreader->setProperty("max_acceleration_scaling_factor", 0.1);

  auto planner_lin_slow_shakeoff = std::make_shared<solvers::CartesianPath>();
  planner_lin_slow_shakeoff->setStepSize(moveit::core::MaxEEFStep(0.01, 0.0));
  planner_lin_slow_shakeoff->setPrecision(cprecision);
  planner_lin_slow_shakeoff->setProperty("max_velocity_scaling_factor", 0.005);
  planner_lin_slow_shakeoff->setProperty("max_acceleration_scaling_factor", 0.05);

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
  DispenseLiquid dispense_liquid(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::BASE_LINK,
                                 ROBOT_LINK::PIPETTE_TCP_LINK, ROS_CONTROLLER::CARTESIAN_FORCE_CONTROLLER_PIPETTE,
                                 joint_position_id, force_controller_pipette_id, ft_sensor_id, pipette_id, feedback_id,
                                 move_to_solution_id);

  EjectTipToBin eject_tip(MOVEIT_PLANNING::PIPETTE_GROUP, MOVEIT_PLANNING::PIPETTE_EEF, ROBOT_LINK::PIPETTE_TCP_LINK,
                          joint_position_id, pipette_id);

  ForwardPipetteSequence forward_pipette_sequence(insert_tip, aspirate_liquid, dispense_liquid, eject_tip, pipette_id);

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

  PushButtonFromStylus push_button = PushButtonFromStylus(MOVEIT_PLANNING::GRIPPER_GROUP,  //
                                                          MOVEIT_PLANNING::GRIPPER_EEF,    //
                                                          joint_position_id);

  SpreadFromPassiveCellSpreader cell_spreader = SpreadFromPassiveCellSpreader(MOVEIT_PLANNING::GRIPPER_GROUP,  //
                                                                              MOVEIT_PLANNING::GRIPPER_EEF,    //
                                                                              joint_position_id);

  // Params
  const double volume_offset_1st_stop = 30.0e-06;  // 30 uL

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_thermo{
    // insert phase
    .insert_distance = {
      .pre_approach = 0.06,  //
      .approach = 0.006,     //
      .pre_retreat = 0.006,  //
      .retreat = 0.1,        //
    },

    .insert_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,
    .insert_contact_force = {
      .target_force = 20,
      .error_scale = 0.4,
    },

    // aspirate phase
    .aspirate_distance = {
      .pre_approach = 0.06,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.2,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 3.5,
      .target_force_feedback = 3,
      .error_scale = 0.4,
      .retreat_offset = 0.0,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,
    .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.1,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .dispense_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.005,
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_tube{
    // insert phase
    .insert_distance = {
      .pre_approach = 0.06,  //
      .approach = 0.006,     //
      .pre_retreat = 0.006,  //
      .retreat = 0.1,        //
    },

    .insert_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,
    .insert_contact_force = {
      .target_force = 20,
      .error_scale = 0.4,
    },

    // aspirate phase
    .aspirate_distance = {
      .pre_approach = 0.1,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,
    .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.06,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .dispense_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.005,
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_on_thermo{
    // insert phase
    .insert_distance = {
      .pre_approach = 0.06,  //
      .approach = 0.006,     //
      .pre_retreat = 0.006,  //
      .retreat = 0.2,        //
    },

    .insert_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,
    .insert_contact_force = {
      .target_force = 20,
      .error_scale = 0.4,
    },

    // aspirate phase
    .aspirate_distance = {
      .pre_approach = 0.1,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.03,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,
    .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.03,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .dispense_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.005,
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_petri{
    // insert phase
    .insert_distance = {
      .pre_approach = 0.06,  //
      .approach = 0.006,     //
      .pre_retreat = 0.006,  //
      .retreat = 0.2,        //
    },

    .insert_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,
    .insert_contact_force = {
      .target_force = 20,
      .error_scale = 0.4,
    },

    // aspirate phase
    .aspirate_distance = {
      .pre_approach = 0.1,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,
    .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.1,
      .approach = 0.015,
      .pre_retreat = 0.015,
      .retreat = 0.15,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,  //
    .dispense_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.0,
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),
    .dispense_to_offset = sodf::RPY(M_PI_2, 0, 0),


    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_petri{
    // insert phase
    .insert_distance = {
      .pre_approach = 0.06,  //
      .approach = 0.006,     //
      .pre_retreat = 0.006,  //
      .retreat = 0.2,        //
    },

    .insert_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,
    .insert_contact_force = {
      .target_force = 20,
      .error_scale = 0.4,
    },

    // aspirate phase
    .aspirate_distance = {
      .pre_approach = 0.1,
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0005,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,
    .aspirate_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.1,
      .approach = 0.015,
      .pre_retreat = 0.015,
      .retreat = 0.15,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,  //
    .dispense_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.0,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.0,
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),
    .dispense_to_offset = sodf::RPY(-M_PI_2, 0, 0).pretranslate(Eigen::Vector3d(-0.0015,0,0)),


    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  {
    auto stage = cartesian_feedback::stopFeedback("stop cartesian feedback", feedback_id.stop);
    t.add(std::move(stage));
  }
  {
    auto stage = pipette_p200::ejectTip("eject tip", pipette_id.send_command, 0.01);
    t.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to start state", joint_interpolation);

    // Set controller id to the post controller id

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);

    stage->setGoal(start_joint_constraint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);

    t.add(std::move(stage));
  }

  /**
   * Open Thermocycler
   */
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
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Pipette 6.5 uL from Reaction1 to Assembly
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C1/insert/head/top/from",  // insert_to
                                   "tip_C1/insert/tip/into",       // aspirate_from
                                   "pcr/container/D1",             // aspirate_to
                                   "tip_C1/insert/tip/into",       // dispense_from
                                   "pcr/container/D3",             // dispense_to
                                   "tip_C1/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   6.5e-06,                        // volume,
                                   0.001,                          // speed,
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Pipette 3.5 uL from Reaction2 to Assembly
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C2/insert/head/top/from",  // insert_to
                                   "tip_C2/insert/tip/into",       // aspirate_from
                                   "pcr/container/E1",             // aspirate_to
                                   "tip_C2/insert/tip/into",       // dispense_from
                                   "pcr/container/D3",             // dispense_to
                                   "tip_C2/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   3.5e-06,                        // volume,
                                   0.001,                          // speed,
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Pipette 11 uL from 2X Gibson to Assembly
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C3/insert/head/top/from",  // insert_to
                                   "tip_C3/insert/tip/into",       // aspirate_from
                                   "tube_2xgibson/container",      // aspirate_to
                                   "tip_C3/insert/tip/into",       // dispense_from
                                   "pcr/container/D3",             // dispense_to
                                   "tip_C3/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   11.0e-06,                       // volume,
                                   0.001,                          // speed,
                                   pipette_seq_tube_to_thermo);    // params
  }

  /**
   * Pipette 1 uL from Dpnl to Assembly
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                        //
                                   pilz_planner_lin,                   //
                                   sodf_map,                           //
                                   "pipette_tcp",                      // insert_from
                                   "tip_C4/insert/head/top/from",      // insert_to
                                   "tip_C4/insert/tip/into",           // aspirate_from
                                   "tube_dpnl/container",              // aspirate_to
                                   "tip_C4/insert/tip/into",           // dispense_from
                                   "pcr/container/D3",                 // dispense_to
                                   "tip_C4/insert/tip/into",           // eject_from
                                   "tip_bin/top",                      // eject_to
                                   volume_offset_1st_stop + 10.0e-06,  // volume_offset_1st_stop
                                   2.0e-06,                            // volume
                                   0.001,                              // speed
                                   6.0e-06,                            // mix volume
                                   0.015,                              // mix speed
                                   5,                                  // mix back and forth
                                   pipette_seq_tube_to_thermo);        // params
  }

  /**
   * Switch Tool: pipette to gripper
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Replace PCR Lid
   */
  {
    std::string from = "pcr_lid/grasp/wide";
    std::string to = "pcr/insert/top/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 5;
    double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          Eigen::Isometry3d::Identity(),  //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat);                       //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler";
    direction.vector.x = -0.2;
    direction.vector.z = 0.05;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Close Thermocycler
   */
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

  /**
   * Grasp Stylus
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.06;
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

  /**
   * Set PCR to 37°C for 5 minutes
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "thermocycler/touchscreen/center";

    // offseted because gripper is not yet calibrated
    Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
    from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

    Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
    to_offset.pretranslate(Eigen::Vector3d(0.005, 0, 0));

    double approach = 0.02;
    double retreat = 0.02;

    std::string end_state = "incubate_bloc_temperature_keyboard";

    std::vector<std::string> end_actions{ "three",            //
                                          "seven",            //
                                          "ok",               //
                                          "hold_time",        //
                                          "infinity",         //
                                          "ok",               //
                                          "lid_temperature",  //
                                          "one",              //
                                          "zero",             //
                                          "five",             //
                                          "ok",               //
                                          "run" };            //

    push_button.pushTouchscreenButtonSequence(*t.stages(),       //
                                              pilz_planner_lin,  //
                                              sodf_map,          //
                                              from,              //
                                              from_offset,       //
                                              to,                //
                                              to_offset,         //
                                              end_state,         //
                                              end_actions,       //
                                              approach,          //
                                              retreat);          //
  }

  /**
   * Wait for a time period
   */
  {
    mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 5.0 * 60.0);
    // mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 10);
  }

  /**
   * Set PCR to 50°C for 60 minutes
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "thermocycler/touchscreen/center";

    // offseted because gripper is not yet calibrated
    Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
    from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

    Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
    to_offset.translate(Eigen::Vector3d(0.005, 0, 0));

    double approach = 0.02;
    double retreat = 0.02;

    std::string end_state = "incubate_bloc_temperature_keyboard";

    std::vector<std::string> end_actions{ "five",             //
                                          "zero",             //
                                          "ok",               //
                                          "hold_time",        //
                                          "infinity",         //
                                          "ok",               //
                                          "lid_temperature",  //
                                          "one",              //
                                          "zero",             //
                                          "five",             //
                                          "ok",               //
                                          "run" };            //

    push_button.pushTouchscreenButtonSequence(*t.stages(),       //
                                              pilz_planner_lin,  //
                                              sodf_map,          //
                                              from,              //
                                              from_offset,       //
                                              to,                //
                                              to_offset,         //
                                              end_state,         //
                                              end_actions,       //
                                              approach,          //
                                              retreat);          //
  }

  /**
   * Wait for a time period
   */
  {
    mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 60.0 * 60.0);
    // mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 10);
  }

  /**
   * Replace Stylus
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "stylus_adapter/insert/stylus/tip/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.15;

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

  /**
   * Grasp Petri Lid Control
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid_control/grasp/head";
    auto from_offset = sodf::RPY(M_PI / 2.0, 0, 0);

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

    grasp_object.setupNoContact(*t.stages(),       //
                                pilz_planner_lin,  //
                                sodf_map,          //
                                from,              //
                                from_offset,
                                to,                    //
                                to_offset,             //
                                approach,              //
                                retreat,               //
                                grasp_speed,           //
                                grasp_force_scaling);  //
  }

  /**
   * Replace Petri Lid Control
   */
  {
    std::string from = "petri_lid_control/insert/base/into";
    std::string to = "petri_lid_control_adapter/insert/petri/from";

    auto to_offset = sodf::RPY(0, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.18;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          to_offset,                      //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat,                        //
                                          0.0924 + 0.02,                  //
                                          0.03);                          //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.y = 0.45;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Pipette 10 uL from MM294 to Petri Dish
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C5/insert/head/top/from",  // insert_to
                                   "tip_C5/insert/tip/into",       // aspirate_from
                                   "tube_MM294/container",         // aspirate_to
                                   "tip_C5/insert/tip/into",       // dispense_from
                                   "petri_control/container",      // dispense_to
                                   "tip_C5/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   10.0e-06,                       // volume
                                   0.001,                          // speed
                                   pipette_seq_tube_to_petri);     // params
  }

  /**
   * Switch Tool: pipette to gripper
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Grasp Spreader
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "spreader/grasp/handle";

    auto from_offset = sodf::RPY(0, sodf::toRadians(45.0), 0);

    auto to_offset = sodf::RPY(0, sodf::toRadians(180.0), 0);
    to_offset.pretranslate(Eigen::Vector3d(0.012, 0, -0.002));

    double approach = 0.1;
    double retreat = 0.1;

    double grasp_speed = 0.25;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t.stages(),           //
                                pilz_planner_lin,      //
                                sodf_map,              //
                                from,                  //
                                from_offset,           //
                                to,                    //
                                to_offset,             //
                                approach,              //
                                retreat,               //
                                grasp_speed,           //
                                grasp_force_scaling);  //
  }

  /**
   *  Reoriente Spreader
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Reoriente Spreader 1", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.x = 0.273 + 1 * 0.0254 + 4 * 0.0254;
    twist.twist.linear.y = -0.018 + -10 * 0.0254;
    twist.twist.linear.z = 0.04 + 0.1;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = sodf::toRadians(-90.0);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Reoriente Spreader
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Reoriente Spreader 2", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.z = sodf::toRadians(90.0);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Allow collision spreader -> reservoir
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Allow collision: spreader -> reservoir");

    stage->allowCollisions("spreader", "reservoir", true);
    stage->allowCollisions("spreader", "newport_base", true);

    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = -0.04 - 0.1;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", planner_lin_slow_shakeoff);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = 0.01;
    direction.vector.y = 0.055;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = 0.03;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.y = -0.055;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Disallow collision spreader -> reservoir
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Disallow collision: spreader -> reservoir");

    stage->allowCollisions("spreader", "reservoir", false);
    stage->allowCollisions("spreader", "newport_base", false);

    t.add(std::move(stage));
  }

  /**
   *  Shake-Off Liquid
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.y = sodf::toRadians(22.5);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  for (std::size_t i = 0; i < SHAKEOFF_BACK_AND_FORTH; ++i)
  {
    {
      auto stage =
          std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

      geometry_msgs::TwistStamped twist;
      twist.header.frame_id = "newport_tabletop";
      twist.twist.angular.y = -(M_PI_4 + sodf::toRadians(22.5));
      stage->setDirection(twist);

      stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
      stage->setIKFrame("spreader");

      passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
      t.add(std::move(stage));
    }
    {
      auto stage =
          std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

      geometry_msgs::TwistStamped twist;
      twist.header.frame_id = "newport_tabletop";
      twist.twist.angular.y = (M_PI_4 + sodf::toRadians(22.5));
      stage->setDirection(twist);

      stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
      stage->setIKFrame("spreader");

      passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
      t.add(std::move(stage));
    }
  }

  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.y = -M_PI_4;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Spread Drop
   */
  {
    std::string from = "spreader/insert/tip/into";
    std::string to = "petri_control/container";

    auto from_offset = sodf::RPY(0, sodf::toRadians(0), 0);

    auto to_offset = sodf::RPY(sodf::toRadians(90), 0, 0);
    // to_offset.pretranslate(Eigen::Vector3d(0.012, 0, -0.002));

    double pre_approach = 0.02;
    double approach = 0.01;
    double pre_retreat = 0.01;
    double retreat = 0.05;

    cell_spreader.setupFromSubstance(*t.stages(),
                                     pilz_planner_lin,      //
                                     planner_lin_spreader,  //
                                     sodf_map,              //
                                     from,                  //
                                     from_offset,           //
                                     to,                    //
                                     to_offset,             //
                                     pre_approach,          //
                                     approach,              //
                                     pre_retreat,           //
                                     retreat);
  }

  /**
   * Replace Spreader
   */
  {
    std::string from = "spreader/grasp/handle";
    std::string to = "spreader_adapter/insert/enclosure/from";

    double pre_insert = 0.05;
    double insert = 0.0325;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 30;
    double error_scaling = 0.2;

    auto from_offset = sodf::RPY(0, M_PI, 0);
    from_offset.pretranslate(Eigen::Vector3d(-0.03, 0, 0));

    auto to_offset = sodf::RPY(0, sodf::toRadians(0), 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    ungrasp_release_object.setupInContact(*t.stages(),       //
                                          pilz_planner_lin,  //
                                          sodf_map,          //
                                          from,              //
                                          from_offset,       //
                                          to,                //
                                          to_offset,         //
                                          pre_insert,        //
                                          insert,            //
                                          pre_retreat,       //
                                          retreat,           //
                                          target_force,      //
                                          error_scaling,     //
                                          0.03 + 0.02,       //
                                          0.03);             //
  }

  /**
   * Grasp Petri Lid Control
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid_control/grasp/head";

    auto to_offset = sodf::RPY(M_PI - M_PI_2, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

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

  /**
   * Replace Petri Lid Control
   */
  {
    std::string from = "petri_lid_control/insert/into";
    std::string to = "petri_control/insert/lid/from";

    auto to_offset = sodf::RPY(0, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          to_offset,                      //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat,                        //
                                          0.0924 + 0.02,                  //
                                          0.03);                          //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.y = 0.45;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Open Thermocycler
   */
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
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Pipette 22 uL from Assembly to MM294
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C6/insert/head/top/from",  // insert_to
                                   "tip_C6/insert/tip/into",       // aspirate_from
                                   "pcr/container/D3",             // aspirate_to
                                   "tip_C6/insert/tip/into",       // dispense_from
                                   "tube_MM294/container",         // dispense_to
                                   "tip_C6/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   22.0e-06,                       // volume,
                                   0.001,                          // speed,
                                   10.0e-06,                       // mix volume
                                   0.018,                          // mix speed
                                   5,                              // mix back and forth
                                   pipette_seq_thermo_to_tube);    // params
  }

  /**
   * Switch Tool: pipette to gripper
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Replace PCR Lid
   */
  {
    std::string from = "pcr_lid/grasp/wide";
    std::string to = "pcr/insert/top/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 5;
    double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          Eigen::Isometry3d::Identity(),  //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat);                       //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler";
    direction.vector.x = -0.2;
    direction.vector.z = 0.05;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Grasp Stylus
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.06;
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

  /**
   * Set PCR to 42°C for infinity
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "thermocycler/touchscreen/center";

    // offseted because gripper is not yet calibrated
    Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
    from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

    Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
    to_offset.translate(Eigen::Vector3d(0.005, 0, 0));

    double approach = 0.02;
    double retreat = 0.02;

    std::string end_state = "incubate_bloc_temperature_keyboard";

    std::vector<std::string> end_actions{ "four",             //
                                          "two",              //
                                          "ok",               //
                                          "hold_time",        //
                                          "infinity",         //
                                          "ok",               //
                                          "lid_temperature",  //
                                          "off",              //
                                          "ok",               //
                                          "run" };            //

    push_button.pushTouchscreenButtonSequence(*t.stages(),       //
                                              pilz_planner_lin,  //
                                              sodf_map,          //
                                              from,              //
                                              from_offset,       //
                                              to,                //
                                              to_offset,         //
                                              end_state,         //
                                              end_actions,       //
                                              approach,          //
                                              retreat);          //
  }

  /**
   * Replace Stylus
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "stylus_adapter/insert/stylus/tip/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.15;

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
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Pipette 200 uL from MM294 to CHOC_TH
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                    //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C7/insert/head/top/from",  // insert_to
                                   "tip_C7/insert/tip/into",       // aspirate_from
                                   "tube_MM294/container",         // aspirate_to
                                   "tip_C7/insert/tip/into",       // dispense_from
                                   "pcr/container/G1",             // dispense_to
                                   "tip_C7/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   20.0e-06,                       // volume_offset_1st_stop
                                   200.0e-06,                      // volume,
                                   0.004,                          // speed,
                                   5.0,                            // aspirate mix back and forth
                                   pipette_seq_tube_to_thermo);    // params
  }

  /**
   * Wait for a time period
   */
  {
    mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 1.0 * 60.0);
    // mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 10);
  }

  /**
   * Pipette 200 uL from CHOC_TH to LB
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                                   //
                                   pilz_planner_lin,                              //
                                   sodf_map,                                      //
                                   "pipette_tcp",                                 // insert_from
                                   "tip_C8/insert/head/top/from",                 // insert_to
                                   "tip_C8/insert/tip/into",                      // aspirate_from
                                   "pcr/container/G1",                            // aspirate_to
                                   "tip_C8/insert/tip/into",                      // dispense_from
                                   "tube_LB/container",                           // dispense_to
                                   "tip_C8/insert/tip/into",                      // eject_from
                                   "tip_bin/top",                                 // eject_to
                                   20.0e-06,                                      // volume_offset_1st_stop
                                   200.0e-06,                                     // volume,
                                   0.001,                                         // speed,
                                   200.0e-06,                                     // volume,
                                   0.004,                                         // speed,
                                   200.0e-06,                                     // mix volume
                                   mimik::task_builder::pipette_p200::MAX_SPEED,  // mix speed
                                   5,                                             // mix back and forth
                                   pipette_seq_thermo_to_tube);                   // params
  }

  /**
   * Switch Tool: pipette to gripper
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Replace PCR Lid
   */
  {
    std::string from = "pcr_lid/grasp/wide";
    std::string to = "pcr/insert/top/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 5;
    double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          Eigen::Isometry3d::Identity(),  //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat);                       //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler";
    direction.vector.x = -0.2;
    direction.vector.z = 0.05;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Grasp Stylus
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.06;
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

  /**
   * Set PCR to Home Menu
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "thermocycler/touchscreen/center";

    // offseted because gripper is not yet calibrated
    Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
    from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

    Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
    to_offset.translate(Eigen::Vector3d(0.005, 0, 0));

    double approach = 0.02;
    double retreat = 0.02;

    std::string end_state = "home";

    std::vector<std::string> end_actions{};

    push_button.pushTouchscreenButtonSequence(*t.stages(),       //
                                              pilz_planner_lin,  //
                                              sodf_map,          //
                                              from,              //
                                              from_offset,       //
                                              to,                //
                                              to_offset,         //
                                              end_state,         //
                                              end_actions,       //
                                              approach,          //
                                              retreat);          //
  }

  /**
   * Replace Stylus
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "stylus_adapter/insert/stylus/tip/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.15;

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

  /**
   * Close Thermocycler
   */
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
  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "thermocycler";
    direction.vector.x = -0.2;
    direction.vector.z = 0.05;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Wait for a time period
   */
  {
    mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 60.0 * 60.0);
    // mimik::task_builder::timeout::setTimeout(*t.stages(), CONTROLLER_ID::TIMEOUT, 10);
  }

  /**
   * Grasp Petri Lid Transform
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid_transform/grasp/head";

    auto to_offset = sodf::RPY(M_PI_2, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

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

  /**
   * Replace Petri Lid Transform
   */
  {
    std::string from = "petri_lid_transform/insert/base/into";
    std::string to = "petri_lid_transform_adapter/insert/petri/from";

    auto to_offset = sodf::RPY(0, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.18;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          to_offset,                      //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat,                        //
                                          0.0924 + 0.02,                  //
                                          0.03);                          //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.y = 0.45;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Switch Tool: gripper to pipette
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Pipette 100 uL of LB to Petri Transform
   */
  {
    forward_pipette_sequence.setup(*t.stages(),                                   //
                                   pilz_planner_lin,                              //
                                   sodf_map,                                      //
                                   "pipette_tcp",                                 // insert_from
                                   "tip_C9/insert/head/top/from",                 // insert_to
                                   "tip_C9/insert/tip/into",                      // aspirate_from
                                   "tube_LB/container",                           // aspirate_to
                                   "tip_C9/insert/tip/into",                      // dispense_from
                                   "petri_transform/container",                   // dispense_to
                                   "tip_C9/insert/tip/into",                      // eject_from
                                   "tip_bin/top",                                 // eject_to
                                   volume_offset_1st_stop,                        // volume_offset_1st_stop
                                   100.0e-06,                                     // volume
                                   mimik::task_builder::pipette_p200::MAX_SPEED,  // speed
                                   5,                                             // aspirate mix back and forth
                                   pipette_seq_tube_to_petri);                    // params
  }

  /**
   * Switch Tool: pipette to gripper
   *
   * Helps IK solver find a pose
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("reorientate tcp", joint_interpolation);

    std::map<std::string, double> joint;
    joint.emplace("panda_joint7", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t.add(std::move(stage));
  }

  /**
   * Grasp Spreader
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "spreader/grasp/handle";

    auto from_offset = sodf::RPY(0, sodf::toRadians(45.0), 0);

    auto to_offset = sodf::RPY(0, sodf::toRadians(180.0), 0);
    to_offset.pretranslate(Eigen::Vector3d(0.012, 0, -0.002));

    double approach = 0.2;
    double retreat = 0.1;

    double grasp_speed = 0.25;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t.stages(),           //
                                pilz_planner_lin,      //
                                sodf_map,              //
                                from,                  //
                                from_offset,           //
                                to,                    //
                                to_offset,             //
                                approach,              //
                                retreat,               //
                                grasp_speed,           //
                                grasp_force_scaling);  //
  }

  /**
   *  Reoriente Spreader
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Reoriente Spreader 1", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.x = 0.273 + 1 * 0.0254 + 4 * 0.0254;
    twist.twist.linear.y = -0.018 + -10 * 0.0254;
    twist.twist.linear.z = 0.04 + 0.1;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = sodf::toRadians(-90.0);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Reoriente Spreader
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Reoriente Spreader 2", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.z = sodf::toRadians(90.0);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Allow collision spreader -> reservoir
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Allow collision: spreader -> reservoir");

    stage->allowCollisions("spreader", "reservoir", true);
    stage->allowCollisions("spreader", "newport_base", true);

    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = -0.04 - 0.1;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }
  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", planner_lin_slow_shakeoff);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = 0.01;
    direction.vector.y = 0.055;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.z = 0.03;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "newport_tabletop";
    direction.vector.y = -0.055;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   * Disallow collision spreader -> reservoir
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
        "Disallow collision: spreader -> reservoir");

    stage->allowCollisions("spreader", "reservoir", false);
    stage->allowCollisions("spreader", "newport_base", false);

    t.add(std::move(stage));
  }

  /**
   *  Shake-Off Liquid
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.y = sodf::toRadians(22.5);
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  for (std::size_t i = 0; i < SHAKEOFF_BACK_AND_FORTH; ++i)
  {
    {
      auto stage =
          std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

      geometry_msgs::TwistStamped twist;
      twist.header.frame_id = "newport_tabletop";
      twist.twist.angular.y = -(M_PI_4 + sodf::toRadians(22.5));
      stage->setDirection(twist);

      stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
      stage->setIKFrame("spreader");

      passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
      t.add(std::move(stage));
    }
    {
      auto stage =
          std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

      geometry_msgs::TwistStamped twist;
      twist.header.frame_id = "newport_tabletop";
      twist.twist.angular.y = (M_PI_4 + sodf::toRadians(22.5));
      stage->setDirection(twist);

      stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
      stage->setIKFrame("spreader");

      passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
      t.add(std::move(stage));
    }
  }

  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.angular.y = -M_PI_4;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("spreader");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
  }

  /**
   *  Spread Drop
   */
  {
    std::string from = "spreader/insert/tip/into";
    std::string to = "petri_transform/container";

    auto from_offset = sodf::RPY(0, sodf::toRadians(0), 0);

    auto to_offset = sodf::RPY(sodf::toRadians(90), 0, 0);
    // to_offset.pretranslate(Eigen::Vector3d(0.012, 0, -0.002));

    double pre_approach = 0.02;
    double approach = 0.01;
    double pre_retreat = 0.01;
    double retreat = 0.05;

    cell_spreader.setupFromSubstance(*t.stages(),
                                     pilz_planner_lin,      //
                                     planner_lin_spreader,  //
                                     sodf_map,              //
                                     from,                  //
                                     from_offset,           //
                                     to,                    //
                                     to_offset,             //
                                     pre_approach,          //
                                     approach,              //
                                     pre_retreat,           //
                                     retreat);
  }

  /**
   * Replace Spreader
   */
  {
    std::string from = "spreader/grasp/handle";
    std::string to = "spreader_adapter/insert/enclosure/from";

    double pre_insert = 0.05;
    double insert = 0.04;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 30;
    double error_scaling = 0.2;

    auto from_offset = sodf::RPY(0, M_PI, 0);
    from_offset.pretranslate(Eigen::Vector3d(-0.03, 0, 0));

    auto to_offset = sodf::RPY(0, sodf::toRadians(0), 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    ungrasp_release_object.setupInContact(*t.stages(),       //
                                          pilz_planner_lin,  //
                                          sodf_map,          //
                                          from,              //
                                          from_offset,       //
                                          to,                //
                                          to_offset,         //
                                          pre_insert,        //
                                          insert,            //
                                          pre_retreat,       //
                                          retreat,           //
                                          target_force,      //
                                          error_scaling,     //
                                          0.03 + 0.02,       //
                                          0.03);             //
  }

  /**
   * Grasp Petri Lid Transform
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid_transform/grasp/head";

    auto to_offset = sodf::RPY(M_PI_2, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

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

  /**
   * Replace Petri Lid Transform
   */
  {
    std::string from = "petri_lid_transform/insert/into";
    std::string to = "petri_transform/insert/lid/from";

    auto to_offset = sodf::RPY(0, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t.stages(),                    //
                                          pilz_planner_lin,               //
                                          sodf_map,                       //
                                          from,                           //
                                          Eigen::Isometry3d::Identity(),  //
                                          to,                             //
                                          to_offset,                      //
                                          pre_insert,                     //
                                          insert,                         //
                                          pre_retreat,                    //
                                          retreat,                        //
                                          0.0924 + 0.02,                  //
                                          0.03);                          //
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.y = 0.45;
    twist.twist.angular.z = sodf::toRadians(-90.0);

    stage->setDirection(twist);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t.add(std::move(stage));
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

  // if (simulation)
  // {
  //   // Execute in simulation
  //   ROS_INFO("Executing solution trajectory (Press ENTER)");
  //   moveit_benchmark_suite::waitForKeyPress();

  //   moveit_msgs::MoveItErrorCodes execute_result;

  //   execute_result = t.execute(*t.solutions().back());

  //   if (execute_result.val != moveit_msgs::MoveItErrorCodes::SUCCESS)
  //     ROS_ERROR_STREAM("Task execution failed and returned: " << execute_result.val);

  //   ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  //   ros::waitForShutdown();
  //   return 0;
  // }

  ROS_INFO("Prepare Best Solution (Press ENTER)");
  moveit_benchmark_suite::waitForKeyPress();

  // Run Task
  // --------
  // introspection needed to populate message
  moveit_task_constructor_msgs::Solution solution_msg;
  auto start = std::chrono::high_resolution_clock::now();
  t.solutions().front()->toMsg(solution_msg, &t.introspection());
  auto stop = std::chrono::high_resolution_clock::now();
  std::cout << "toMsg = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

  std::size_t pool_id = 0;
  planning_scene::PlanningSceneConstPtr end_scene;

  start = std::chrono::high_resolution_clock::now();
  task_manager->setInitialPlanningScene(initial_scene_const, pool_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "setInitialPlanningScene = "
            << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

  start = std::chrono::high_resolution_clock::now();
  task_manager->addSolution(solution_msg, pool_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "addSolution = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count()
            << std::endl;

  start = std::chrono::high_resolution_clock::now();
  task_manager->executeSolution(pool_id, end_scene);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "executeSolution = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count()
            << std::endl;

  // ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  // ros::waitForShutdown();
}
