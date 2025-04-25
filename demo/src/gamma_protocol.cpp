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
#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/property_names.h>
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
#include <mimik/task_builder/tool/mimik_pipette_p200.h>
#include <mimik/task_builder/tool/robotiq_gripper_2f140.h>

#include <mimik/task_builder/sodf/sodf_to_moveit.h>

#include <mimik/task_builder/sodf/backligh_module.h>
#include <mimik/task_builder/sodf/electrophoresis.h>
#include <mimik/task_builder/sodf/newport.h>
#include <mimik/task_builder/sodf/pcr.h>
#include <mimik/task_builder/sodf/petri.h>
#include <mimik/task_builder/sodf/stylus.h>
#include <mimik/task_builder/sodf/thermocycler.h>
#include <mimik/task_builder/sodf/tip.h>
#include <mimik/task_builder/sodf/tube.h>

#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include <sodf/geometry/transform.h>
#include <sodf/geometry/utilities.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/container.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/transform.h>
#include <sodf/conversion.h>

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

#include <opencv2/highgui/highgui.hpp>

#include <mimik/vision/realsense.h>
#include <mimik/vision/opencv.h>
#include <ros_colony_morphology/GetColonyMorphology.h>

#include <mimik/task_demo/constants.h>
#include <eigen_conversions/eigen_msg.h>
#include <moveit_msgs/GetPlanningScene.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";

std::shared_ptr<mimik::task_execution::ur_robot_controllers::SetIO> ur_set_io;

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
        "pcr_lid", tf, "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/4k.stl");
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

    std::cout << "tube rack=\n" << frame.matrix();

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
    backlight_base = createMimikBacklightModuleBase("backlight_base", tf);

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

    backlight_cover = createMimikBacklightModuleCover("backlight_cover", tf);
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

  std::string merge_controller_id = "joint_position_controller";

  // Camera
  // mimik::vision::RealSenseCamera rs(nh, "/camera");
  // if (!simulation)
  //   rs.disableStreamingSensors();

  // MTC task
  using namespace mimik::task_builder;
  using namespace moveit::task_constructor;
  using namespace mimik::task_demo;

  sodf::ObjectMap sodf_map;
  std::vector<moveit_msgs::CollisionObject> collision_objects;
  buildObjects(sodf_map, collision_objects);

  // Construct Task
  // --------------
  Task t1;
  t1.stages()->setName("Gamma Protocol (UR)");

  t1.loadRobotModel();
  t1.setProperty("group", MOVEIT_PLANNING::PIPETTE_GROUP);
  t1.setProperty("eef", MOVEIT_PLANNING::PIPETTE_EEF);

  moveit::task_constructor::Stage* monitoring_stage_ptr;
  auto initial_scene = std::make_shared<planning_scene::PlanningScene>(t1.getRobotModel());
  auto initial_scene_const = std::const_pointer_cast<planning_scene::PlanningScene>(initial_scene);
  auto& state = initial_scene->getCurrentStateNonConst();
  std::map<std::string, double> start_joint_constraint = {
    { "ur_elbow_joint", 1.3243558 },     { "ur_shoulder_lift_joint", -1.4725343 },
    { "ur_shoulder_pan_joint", 0.45 },   { "ur_wrist_1_joint", 4.13503406 },
    { "ur_wrist_2_joint", -1.87919601 }, { "ur_wrist_3_joint", -1.2394979635821741 }
  };

  // Base     =  25.78
  // Shoulder = -84.36
  // Elbow    =  75.88
  // Wrist 1  =  236.92
  // Wrist 2  = -107.67
  // Wrist 3  = -71.018

  if (simulation)
  {
    // Fixed state
    {
      for (const auto& position : start_joint_constraint)
        state.setJointPositions(position.first, &position.second);

      for (const auto& object : collision_objects)
      {
        ROS_INFO_STREAM("Processing: " << object.id);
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

  // Params
  const double volume_offset_1st_stop = 5.0e-06;  // 5 uL

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_thermo
  {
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
      .retreat_offset = 0.001,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,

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

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_electrophoresis{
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
      .retreat_offset = 0.0005,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.005,

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_electrophoresis{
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
      .retreat = 0.15,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.001,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.15,
      .approach = 0.03,
      .pre_retreat = 0.03,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,  //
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
    .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0),
    sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)), .dispense_to_offset = sodf::RPY(M_PI_2, 0, 0),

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
      .retreat_offset = 0.001,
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
  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_petri_to_thermo{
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

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,  //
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
      .approach = 0.005,
      .pre_retreat = 0.005,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::WITH_CONTACT,  //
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
    // .dispense_from_offset = sodf::RPY(0, sodf::toRadians(0), sodf::toRadians(0)).pretranslate(Eigen::Vector3d(0,0,0)),
    // .dispense_to_offset = sodf::RPY(-M_PI_2, 0, 0).pretranslate(Eigen::Vector3d(-0.0015,0,0)),

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_thermo_to_gel{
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
      .retreat_offset = 0.0005,
  },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .dispense_below_liquid_distance = 0.005,

    // eject phase
    .eject_distance = {
      .pre_approach = 0.0,
      .approach = 0.1,
      .pre_retreat = 0.0,
      .retreat = 0.1,
    },
  };

  const mimik::task_builder::ForwardPipetteSequence::Parameters pipette_seq_tube_to_gel{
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
      .retreat = 0.15,
    },

    .aspirate_approach_contact = mimik::task_builder::ApproachContactType::ALTERNATE,  //
    .aspirate_contact_force = {
      .target_force = 5.5,
      .target_force_feedback = 4.5,
      .error_scale = 0.4,
      .retreat_offset = 0.001,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
    },
    .aspirate_below_liquid_distance = 0.005,

    // dispense phase
    .dispense_distance = {
      .pre_approach = 0.15,
      .approach = 0.03,
      .pre_retreat = 0.03,
      .retreat = 0.1,
    },

    .dispense_approach_contact = mimik::task_builder::ApproachContactType::NO_CONTACT,  //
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
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);

    t1.add(std::move(stage));
  }
  /**
   * Open Thermocycler
   */
  {
    biorad::thermocycler_t100::openLid(*t1.stages(),                    //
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
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t1.add(std::move(stage));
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
    joint.emplace("ur_wrist_3_joint", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t1.add(std::move(stage));
  }

  /**
   * Pipette 75 uL from 2X_Mix to MM
   */
  {
    forward_pipette_sequence.setup(*t1.stages(),                   //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C1/insert/head/top/from",  // insert_to
                                   "tip_C1/insert/tip/into",       // aspirate_from
                                   "tube_2xmix/container",         // aspirate_to
                                   "tip_C1/insert/tip/into",       // dispense_from
                                   "pcr/container/E3",             // dispense_to
                                   "tip_C1/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   75.0e-06,                       // volume,
                                   0.001,                          // speed,
                                   pipette_seq_tube_to_thermo);    // params
  }

  /**
   * Pipette 45 uL from Water to MM
   */
  {
    forward_pipette_sequence.setup(*t1.stages(),                   //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C2/insert/head/top/from",  // insert_to
                                   "tip_C2/insert/tip/into",       // aspirate_from
                                   "pcr/container/E5",             // aspirate_to
                                   "tip_C2/insert/tip/into",       // dispense_from
                                   "pcr/container/E3",             // dispense_to
                                   "tip_C2/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   45.0e-06,                       // volume,
                                   0.001,                          // speed,
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Pipette 6 uL from Primer_F to MM
   */
  {
    forward_pipette_sequence.setup(*t1.stages(),                   //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C3/insert/head/top/from",  // insert_to
                                   "tip_C3/insert/tip/into",       // aspirate_from
                                   "pcr/container/E1",             // aspirate_to
                                   "tip_C3/insert/tip/into",       // dispense_from
                                   "pcr/container/E3",             // dispense_to
                                   "tip_C3/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   6.0e-06,                        // volume,
                                   0.001,                          // speed,
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Pipette 6 uL from Primer_R to MM
   */
  {
    forward_pipette_sequence.setup(*t1.stages(),                   //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C4/insert/head/top/from",  // insert_to
                                   "tip_C4/insert/tip/into",       // aspirate_from
                                   "pcr/container/F1",             // aspirate_to
                                   "tip_C4/insert/tip/into",       // dispense_from
                                   "pcr/container/E3",             // dispense_to
                                   "tip_C4/insert/tip/into",       // eject_from
                                   "tip_bin/top",                  // eject_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   6.0e-06,                        // volume,
                                   0.001,                          // speed,
                                   6.0e-06,                        // volume,
                                   0.001,                          // speed,
                                   50.0e-06,                       // dispense mix volume
                                   0.005,                          // dispense mix speed,
                                   5,                              // dispense mix back and forth
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Aspirate enough volume from MM to dispense 5 × 24 µL,
   * compensating for calibration slope/intercept and avoiding air intake.
   */
  {
    // Desired total volume to dispense (5 × 24 µL)
    double dispense_volume = 5 * 24.0e-06;

    // Extra volume aspirated to ensure accuracy due to calibration and to prevent air intake
    double extra_volume_for_calibration = 10e-06;  // to compensate for slope/intercept errors
    double safety_offset_volume = 3e-06;           // ensure no air is aspirated

    // Total volume to aspirate
    double aspirate_volume = dispense_volume + extra_volume_for_calibration + safety_offset_volume;

    forward_pipette_sequence.setup(*t1.stages(),                   //
                                   pilz_planner_lin,               //
                                   sodf_map,                       //
                                   "pipette_tcp",                  // insert_from
                                   "tip_C5/insert/head/top/from",  // insert_to
                                   "tip_C5/insert/tip/into",       // aspirate_from
                                   "pcr/container/E3",             // aspirate_to
                                   volume_offset_1st_stop,         // volume_offset_1st_stop
                                   aspirate_volume,                // volume,
                                   0.001,                          // speed,
                                   pipette_seq_on_thermo);         // params
  }

  /**
   * Dispense 24uL to R_1/../R_5
   */
  {
    std::vector<std::string> container_ids{ "H1", "H2", "H3", "H4", "H5" };

    for (std::size_t i = 0; i < container_ids.size(); ++i)
    {
      std::string from = "tip_C5/insert/tip/into";
      std::string to = "pcr/container/" + container_ids[i];

      double pre_approach = 0.025;
      double approach = 0.005;
      double pre_retreat = approach;
      double retreat = 0.025;
      bool dispense_all = false;

      if (i == container_ids.size() - 1)
      {
        // pre_approach = 0.1;
        // approach = 0.005;
        // pre_retreat = approach;
        retreat = 0.1;
      }
      // else
      // {
      //   pre_approach = 0.025;
      //   approach = 0.005;
      //   pre_retreat = approach;
      //   retreat = 0.025;
      // }

      ApproachContactForce contact_force;
      contact_force.target_force = 5.5;
      contact_force.target_force_feedback = 4.5;
      contact_force.error_scale = 0.4;
      contact_force.retreat_offset = 0.0005;

      double min_distance_above_bottom = 0.005;
      double distance_below_liquid = 0.005;
      double volume = 24.0e-06;
      double speed = 0.001;
      size_t back_and_forth = 0;

      dispense_liquid.setupAlternate(*t1.stages(),                   //
                                     monitoring_stage_ptr,           //
                                     pilz_planner_lin,               //
                                     sodf_map,                       //
                                     from,                           //
                                     Eigen::Isometry3d::Identity(),  //
                                     to,                             //
                                     Eigen::Isometry3d::Identity(),  //
                                     distance_below_liquid,          //
                                     min_distance_above_bottom,      //
                                     pre_approach,                   //
                                     approach,                       //
                                     pre_retreat,                    //
                                     retreat,                        //
                                     contact_force,                  //
                                     volume,                         //
                                     speed,                          //
                                     0.0,                            // mix volume
                                     0.0,                            // mix speed
                                     back_and_forth,                 //
                                     dispense_all);                  //
    }
  }

  /**
   * Eject Tip
   */
  {
    std::string from = "tip_C5/insert/tip/into";
    std::string to = "tip_bin/top";
    double pre_approach = 0.0;
    double approach = 0.1;
    double pre_retreat = 0.0;
    double retreat = 0.1;
    eject_tip.setupNoContact(*t1.stages(),      //
                             pilz_planner_lin,  //
                             sodf_map,          //
                             from,              //
                             to,
                             pre_approach,  //
                             approach,      //
                             pre_retreat,   //
                             retreat);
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
    joint.emplace("ur_wrist_3_joint", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t1.add(std::move(stage));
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

    ungrasp_release_object.setupNoContact(*t1.stages(),                   //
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
    t1.add(std::move(stage));
  }

  /**
   * Grasp Petri Lid
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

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
   * Replace Petri Lid
   */
  {
    std::string from = "petri_lid/insert/base/into";
    std::string to = "petri_lid_adapter/insert/petri/from";

    auto to_offset = sodf::RPY(-M_PI_2, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.18;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t1.stages(),                   //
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
   * Open Gripper (Full)
   */
  {
    mimik::task_builder::robotiq::gripper_2f140::openGripper(
        *t1.stages(), gripper_id.send_command, mimik::task_builder::robotiq::gripper_2f140::MAX_SPEED, 0.0);
  }

  /**
   * Prepare for Picture (wo subframes)
   */
  double picture_depth = 0.15;
  double gel_height = 0;
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to picture", pilz_planner_lin);

    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = "petri";

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);

    if (auto petri = sodf_map.find("petri"); petri != sodf_map.end())
    {
      auto container = petri->second->getElement<sodf::elements::Container>("container");
      gel_height = container->getCurrentHeight();
    }
    else
    {
      throw std::runtime_error("");
    }

    ROS_INFO_STREAM("gel height = " << gel_height);

    auto pose = sodf::getRootToElementFrameEigen(sodf_map, goal.header.frame_id, "container");
    std::cout << "container wrt. petri\n" << pose.matrix() << std::endl;
    pose.translate(Eigen::Vector3d(-picture_depth - gel_height, 0.0, 0.0));
    std::cout << "pose.translate\n" << pose.matrix() << std::endl;

    auto r = sodf::RPY(M_PI, 0, 0);

    pose = pose * r;
    std::cout << "pose * r\n" << pose.matrix() << std::endl;

    tf::poseEigenToMsg(pose, goal.pose);
    stage->setGoal(goal);

    auto offset = sodf::RPY(0, -M_PI_2, M_PI_2);
    stage->setIKFrame(offset, "camera_color_optical_frame");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t1.add(std::move(stage));
  }

  // ----
  try
  {
    if (!t1.plan(5))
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

  // ROS_INFO("Prepare Best Solution (Press ENTER)");
  // moveit_benchmark_suite::waitForKeyPress();

  // Run Task
  // --------
  std::size_t pool_id = 0;
  planning_scene::PlanningSceneConstPtr end_scene;

  // introspection needed to populate message
  moveit_task_constructor_msgs::Solution solution_msg;
  auto start = std::chrono::high_resolution_clock::now();
  t1.solutions().front()->toMsg(solution_msg, &t1.introspection());
  auto stop = std::chrono::high_resolution_clock::now();
  std::cout << "toMsg = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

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
  task_manager->executeSolution(pool_id, end_scene, merge_controller_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "executeSolution = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count()
            << std::endl;

  const auto& world = end_scene->getWorld();
  const auto& obj = world->getObject("thermocycler");

  for (std::size_t i = 0; i < obj->shape_poses_.size(); ++i)
  {
    ROS_ERROR_STREAM("shape_pose" << i << ":\n" << obj->shape_poses_[i].matrix());
  }
  for (std::size_t i = 0; i < obj->global_shape_poses_.size(); ++i)
  {
    ROS_ERROR_STREAM("global shape_pose" << i << ":\n" << obj->global_shape_poses_[i].matrix());
  }

  // Turn ON Digital Output 0
  {
    ur_msgs::SetIORequest request;
    request.fun = request.FUN_SET_DIGITAL_OUT;
    request.pin = 0;
    request.state = request.STATE_ON;

    if (!ur_set_io->run(request))
      return 0;
  }

  /// Find best picking colonies
  mimik::vision::RealSenseCamera rs(nh, "/camera");
  rs.enableStreamingSensors();

  std::vector<Eigen::Vector2d> colonies_pixel_coord;
  ros::ServiceClient client = nh.serviceClient<ros_colony_morphology::GetColonyMorphology>("get_colony_morphology");
  {
    // set ROI
    double radius = 0.0883 / 2.0;
    sensor_msgs::CameraInfo::ConstPtr info_msg;
    std::cout << "before while loop\n";
    while (info_msg == nullptr)
    {
      info_msg = rs.getRGBCameraInfo();
      ros::Duration(0.01).sleep();
    }

    // biggest square inside a circle
    Eigen::Vector3d point1{ -0.707 * radius, -0.707 * radius, picture_depth - (0.015 - 0.00185) };  // upper-lefr
    Eigen::Vector3d point2{ 0.707 * radius, 0.707 * radius, picture_depth - (0.015 - 0.00185) };    // down-right
    Eigen::Vector3d point_test{ 0, 0, picture_depth - (0.015 - 0.00185) };                          // down-right

    std::cout << "point1=\n" << point1.matrix() << std::endl;
    std::cout << "point2=\n" << point2.matrix() << std::endl;

    Eigen::Vector2d pixels1;
    Eigen::Vector2d pixels2;
    Eigen::Vector2d pixels_test;
    mimik::vision::projection(info_msg, point1, pixels1);
    mimik::vision::projection(info_msg, point2, pixels2);
    mimik::vision::projection(info_msg, point_test, pixels_test);

    std::cout << "pixels1=\n" << pixels1.matrix() << std::endl;
    std::cout << "pixels2=\n" << pixels2.matrix() << std::endl;
    std::cout << "pixels_test=\n" << pixels_test.matrix() << std::endl;

    int left = static_cast<int>(pixels1[0]);
    int top = static_cast<int>(pixels1[1]);
    int right = static_cast<int>(pixels2[0]);
    int bottom = static_cast<int>(pixels2[1]);

    std::cout << "left = " << left << std::endl;
    std::cout << "top = " << top << std::endl;
    std::cout << "right = " << right << std::endl;
    std::cout << "bottom = " << bottom << std::endl;

    std::cout << "pixels1 - pixels2" << (pixels1 - pixels2).matrix() << std::endl;
    std::cout << "norm(pixels1 - pixels2)" << (pixels1 - pixels2).norm() << std::endl;

    // rs.enableStreamingSensors();
    // Exposure using ROI
    rs.setRGBAutoExposureROI(left, right, top, bottom);

    std::cout << "Sleeping for 10 seconds" << std::endl;
    // Auto Exposure
    // rs.disableStreamingSensors();
    // rs.enableStreamingSensors();

    // wait 3 sconds

    ros::Duration(10).sleep();

    // take stream
    auto image = rs.getRGBImage();
    if (!image)
      throw std::runtime_error("no image");

    auto last = image->header.stamp.toNSec();

    auto cv_image = cv_bridge::toCvCopy(image);
    cv::Mat rgb_mat;
    cv::cvtColor(cv_image->image, rgb_mat, cv::COLOR_BGR2RGB);

    cv::imwrite("/home/captain-yoshi/ws/Mimik/colony_analysis_image_bank/original_picture.png", rgb_mat);

    // cv::namedWindow("mimik");
    // cv::imshow("mimik", cv_image->image);
    // cv::waitKey(0);

    // analyse
    ros_colony_morphology::GetColonyMorphologyRequest req;
    ros_colony_morphology::GetColonyMorphologyResponse res;
    req.max_cells = 15;

    req.image = *image;
    req.mask_petri_dish = true;
    req.dish_diameter = static_cast<int>((pixels1 - pixels2).norm());
    // req.dish_diameter = 882;
    // req.dish_offset =
    //     static_cast<int>(static_cast<double>(req.dish_diameter) * 7.0 / 100.0);  // reduce by 15% of dimater
    double dish_offset = 0.041;  // in meters
    req.dish_offset =
        req.dish_diameter / 2.0 - mimik::vision::convertDistanceToPixel(info_msg, picture_depth, dish_offset);
    std::cout << " convert distance 88.3mm to pixel: "
              << mimik::vision::convertDistanceToPixel(info_msg, picture_depth, dish_offset) << std::endl;

    req.nn_query_size = 10;

    // req.dish_offset = 134;
    req.weight_area = 2.0;
    req.weight_compactness = 1.0;
    req.weight_eccentricity = 0.25;
    req.weight_nn_collision_distance = 2.0;
    req.weight_solidity = 1.0;

    req.cell_min_diameter = 5;
    req.cell_max_diameter = 0;
    req.cell_min_compactness = 0.6;
    req.cell_min_solidity = 0.85;
    req.cell_max_eccentricity = 0.8;

    req.std_weight_diameter = 2.5;

    req.send_image_result = false;
    req.save_path = "/home/captain-yoshi/ws/Mimik/bio-protocol-data";

    req.save_circle_detection = true;      // subplot of circle detection algorithm [png]
    req.save_segmentation_process = true;  // subplot of all the segmentation (after circle detection) [png]
    req.save_cell_annotation = true;       // annotated cell wrt. the cell_quality metric [png]
    req.save_properties = true;            // metrics of region properties [xlsx]

    std::cout << "dish_diameter = " << req.dish_diameter << std::endl;
    std::cout << "dish_offset = " << req.dish_offset << std::endl;

    if (!client.call(req, res))
      throw std::runtime_error("Call to GetColonyMorphology failed");

    // res.image_result

    // cv::namedWindow("W1");

    if (res.cell_metrics.empty())
      throw std::runtime_error("Failed to find colonies");

    // Discard if
    Eigen::Vector2d center_pixels;
    mimik::vision::projection(info_msg, Eigen::Vector3d(0, 0, picture_depth), center_pixels);

    for (const auto& metric : res.cell_metrics)
    {
      Eigen::Vector2d colony_pixels = Eigen::Vector2d(metric.centroid_global[1], metric.centroid_global[0]);
      Eigen::Vector2d colony_pixels_locals = Eigen::Vector2d(metric.centroid_local[0], metric.centroid_local[1]);
      std::cout << "colony_pixel global:\n" << colony_pixels.matrix() << std::endl;
      std::cout << "colony_pixel local:\n" << colony_pixels_locals.matrix() << std::endl;

      // get distance from center
      double colony_dist_from_center = (center_pixels - colony_pixels).norm();

      // if(colony_dist_from_center < (req.dish_diameter/2.0) - )
      colonies_pixel_coord.push_back(colony_pixels);
    }
  }

  // Turn off camera stream, saves CPU cycles
  {
    if (!rs.disableStreamingSensors())
    {
      return 0;
    }
  }

  // Turn Off Digital Output 0
  {
    ur_msgs::SetIORequest request;
    request.fun = request.FUN_SET_DIGITAL_OUT;
    request.pin = 0;
    request.state = request.STATE_OFF;

    if (!ur_set_io->run(request))
      return 0;
  }

  // Transform to point coordinates
  std::vector<Eigen::Vector3d> petri_to_colony_translations;  // wrt petri gel (X axis points towards the gel)
  {
    auto global_to_petri = end_scene->getFrameTransform("petri");
    const auto& global_to_camera = end_scene->getFrameTransform("camera_color_optical_frame");
    auto info_msg = rs.getRGBCameraInfo();

    for (const auto& pixel : colonies_pixel_coord)
    {
      Eigen::Vector3d camera_to_colony_translation;
      mimik::vision::deprojection(info_msg, pixel, picture_depth, camera_to_colony_translation);

      Eigen::Vector3d petri_to_colony_translation;
      petri_to_colony_translation = global_to_petri.inverse() * global_to_camera * camera_to_colony_translation;

      petri_to_colony_translations.push_back(petri_to_colony_translation);
      std::cout << "petri_to_colony_translation:\n" << petri_to_colony_translation.matrix() << std::endl;
    }
  }

  // wrt petri gel (X axis points towards the gel)
  // std::vector<Eigen::Vector3d> petri_to_colony_translations{

  //   Eigen::Vector3d(0.0323967, 0.0076627, 0.0018497),   Eigen::Vector3d(-0.0044537, -0.0187127, 0.0018497),
  //   Eigen::Vector3d(-0.0230591, 0.00186748, 0.0018497), Eigen::Vector3d(-0.00888061, 0.0177163, 0.0018497),
  //   Eigen::Vector3d(0.0038998, 0.00114924, 0.0018497),  Eigen::Vector3d(0.0117797, 0.0196269, 0.0018497),
  // };

  // Task Second Phase
  // -----------------
  Task t2;
  t2.stages()->setName("Second task");

  t2.setRobotModel(t1.getRobotModel());
  t2.setProperty("group", MOVEIT_PLANNING::PIPETTE_GROUP);
  t2.setProperty("eef", MOVEIT_PLANNING::PIPETTE_EEF);

  /**
   * Current state
   */
  {
    auto stage = std::make_unique<stages::FixedState>("fixed state");
    stage->setState(std::const_pointer_cast<planning_scene::PlanningScene>(end_scene));

    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = "camera_color_optical_frame";
    direction.vector.z = -0.245;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::CAMERA_COLOR_OPTICAL_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   * Grasp Petri Lid
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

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
   * Replace Petri Lid
   */
  {
    std::string from = "petri_lid/insert/base/into";
    std::string to = "petri/insert/lid/from";

    auto to_offset = sodf::RPY(-M_PI_2, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.18;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t1.stages(),                   //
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

    grasp_object.setupNoContact(*t2.stages(),          //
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
    t2.add(std::move(stage));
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
    joint.emplace("ur_wrist_3_joint", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t2.add(std::move(stage));
  }

  /**
   * Pick Colony 1..5
   */
  for (std::size_t i = 0; i < 5; ++i)
  {
    /**
     * Insert Tip
     */
    {
      double pre_approach = 0.06;
      double approach = 0.006;
      double pre_retreat = 0.006;
      double retreat = 0.2;

      insert_tip.setupNoContact(*t2.stages(),      //
                                nullptr,           //
                                pilz_planner_lin,  //
                                sodf_map,          //
                                "pipette_tcp",     // insert_from
                                Eigen::Isometry3d::Identity(),
                                "tip_C" + std::to_string(i + 6) + "/insert/head/top/from",  // insert_to
                                Eigen::Isometry3d::Identity(),
                                pre_approach,  //
                                approach,      //
                                pre_retreat,   //
                                retreat);      //
    }

    /**
     * Move to First Stop Pipette
     */
    {
      auto stage = mimik::task_builder::pipette_p200::moveToFirstStop("move to 1st stop", pipette_id.send_command,
                                                                      volume_offset_1st_stop,
                                                                      mimik::task_builder::pipette_p200::MAX_SPEED);
      t2.add(std::move(stage));
    }

    double distance_offset = 0.001;
    std::vector<Eigen::Vector3d> translation_offsets{
      // wrt. the petri frame
      Eigen::Vector3d(0, 0, 0),
      Eigen::Vector3d(distance_offset, 0, 0),
      Eigen::Vector3d(0.707 * distance_offset, 0.707 * distance_offset, 0),
      Eigen::Vector3d(0, distance_offset, 0),
      Eigen::Vector3d(-0.707 * distance_offset, 0.707 * distance_offset, 0),
      Eigen::Vector3d(-distance_offset, 0, 0),
      Eigen::Vector3d(-0.707 * distance_offset, -0.707 * distance_offset, 0),
      Eigen::Vector3d(0, -distance_offset, 0),
      Eigen::Vector3d(0.707 * distance_offset, -0.707 * distance_offset, 0),

    };

    for (std::size_t trans_index = 0; trans_index < translation_offsets.size(); ++trans_index)
    {
      auto petri_to_colony_offset = Eigen::Isometry3d::Identity();
      petri_to_colony_offset.translate(petri_to_colony_translations[i]);
      petri_to_colony_offset.translate(translation_offsets[trans_index]);

      auto move_to_wrapper = std::make_unique<StageWrapper>();
      move_to_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_id.controller));
      auto pre_approach_wrapper = std::make_unique<StageWrapper>();
      {
        pre_approach_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_id.controller));

        auto stage = mimik::task_builder::pause::setPause("pause execution", CONTROLLER_ID::PAUSE);

        // pre_approach_wrapper->insertStageAfter(std::move(stage));
      }

      auto approach_wrapper = std::make_unique<StageWrapper>();
      {
        approach_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_id.controller));

        auto stage = mimik::task_builder::pause::setPause("pause execution", CONTROLLER_ID::PAUSE);

        // approach_wrapper->insertStageAfter(std::move(stage));
      }

      auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
      pre_retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_id.controller));
      auto retreat_wrapper = std::make_unique<StageWrapper>();
      retreat_wrapper->insertCallback(passthrough_controllers::executeTrajectory(joint_position_id.controller));
      double pre_approach_distance;
      double approach_distance;
      double pre_retreat_distance;
      double retreat_distance;
      if (trans_index == 0)
      {
        pre_approach_distance = 0.12;
        approach_distance = 0.003;
        pre_retreat_distance = 0.003;
        retreat_distance = 0.01;
      }
      else if (trans_index == translation_offsets.size() - 1)
      {
        pre_approach_distance = 0.01;
        approach_distance = 0.003;
        pre_retreat_distance = 0.003;
        retreat_distance = 0.12;
      }
      else
      {
        pre_approach_distance = 0.01;
        approach_distance = 0.003;
        pre_retreat_distance = 0.003;
        retreat_distance = 0.01;
      }

      // split object and element
      std::string from = "tip_C" + std::to_string(i + 6) + "/insert/tip/into";
      std::string to = "petri/container";

      std::string_view from_object_sv, from_element_sv;
      sodf::splitObjectElement(from, from_object_sv, from_element_sv);

      std::string_view to_object_sv, to_element_sv;
      sodf::splitObjectElement(to, to_object_sv, to_element_sv);

      ROS_ERROR_STREAM("from object = " << from_object_sv);
      ROS_ERROR_STREAM("from element = " << from_element_sv);

      // find objects
      auto from_object = sodf_map.find(from_object_sv);
      if (from_object == sodf_map.end() && !from_element_sv.empty())
        throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

      auto to_object = sodf_map.find(to_object_sv);
      if (to_object == sodf_map.end() && !to_element_sv.empty())
        throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

      // Compute offset base on object map
      Eigen::Isometry3d from_frame_offset = Eigen::Isometry3d::Identity();
      Eigen::Isometry3d to_frame_offset = petri_to_colony_offset;

      if (!from_element_sv.empty())
        from_frame_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_frame_offset;

      if (!to_element_sv.empty())
      {
        // to_frame_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_frame_offset;

        auto element_frame = to_object->second->displayInRootEigen(std::string(to_element_sv));
        element_frame.translation() =
            Eigen::Vector3d(0, 0, 0);  // remove translation, already contained in the colony offset

        // to_frame_offset.translate(Eigen::Vector3d(0, 0, 0.0005));
        ROS_WARN_STREAM("to_frame_offset1 (wrt. petri) =\n" << to_frame_offset.matrix());
        to_frame_offset = to_frame_offset * element_frame;
      }

      ROS_WARN_STREAM("from_frame_offset (wrt. pipette_tcp) =\n" << from_frame_offset.matrix());
      ROS_WARN_STREAM("to_frame_offset2 (wrt. petri) =\n" << to_frame_offset.matrix());

      // Apply offset o 2.27mm + 1mm to enter it
      {
        to_frame_offset.pretranslate(Eigen::Vector3d(0, 0, -0.00227 - 0.001));
      }
      ROS_WARN_STREAM("to_frame_offset3 (wrt. petri) =\n" << to_frame_offset.matrix());

      // std::cout << "from_frame_offset:\n" << from_frame_offset.matrix() << std::endl;
      // std::cout << "to_frame_offset:\n" << to_frame_offset.matrix() << std::endl;

      // auto to_offset_translation = to_frame_offset.translation();
      // to_frame_offset.translation() = Eigen::Vector3d(0, 0, 0);
      // to_frame_offset.pretranslate(to_offset_translation);

      approachRetreat(*t2.stages(),                             //
                      pilz_planner_lin,                         //
                      "pick colony #" + std::to_string(i + 1),  //
                      MOVEIT_PLANNING::PIPETTE_GROUP,           //
                      MOVEIT_PLANNING::PIPETTE_EEF,             //
                      std::string(from_object_sv),              //
                      from_frame_offset,                        //
                      "petri",                                  //
                      to_frame_offset,                          //
                      pre_approach_distance,                    //
                      approach_distance,                        //
                      pre_retreat_distance,                     //
                      retreat_distance,                         //
                      std::move(nullptr),
                      std::move(move_to_wrapper),       //
                      std::move(pre_approach_wrapper),  //
                      std::move(approach_wrapper),      //
                      std::move(pre_retreat_wrapper),   //
                      std::move(retreat_wrapper));      //
    }

    /**
     * Place Colony in R_1..R_5
     */
    {
      forward_pipette_sequence.setup(*t2.stages(),                                          //
                                     pilz_planner_lin,                                      //
                                     sodf_map,                                              //
                                     "",                                                    // insert_from
                                     "",                                                    // insert_to
                                     "",                                                    // aspirate_from
                                     "",                                                    // aspirate_to
                                     "tip_C" + std::to_string(i + 6) + "/insert/tip/into",  // dispense_from
                                     "pcr/container/H" + std::to_string(i + 1),             // dispense_to
                                     "tip_C" + std::to_string(i + 6) + "/insert/tip/into",  // eject_from
                                     "tip_bin/top",                                         // eject_to
                                     volume_offset_1st_stop,                                // volume_offset_1st_stop
                                     0.0,                                                   // aspirate_volume
                                     0.0,                                                   // aspirate_speed
                                     0,                             // aspirate_mix_back_and_forth
                                     20.0e-06,                      // dispense volume
                                     0.005,                         // dispense_speed
                                     20.0e-06,                      // dispense_mix volume
                                     0.005,                         // dispense_mix speed
                                     5,                             // dispense_mix_back_and_forth
                                     pipette_seq_petri_to_thermo);  // params
    }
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
    joint.emplace("ur_wrist_3_joint", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t2.add(std::move(stage));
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

    ungrasp_release_object.setupNoContact(*t2.stages(),                   //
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
   * Grasp Petri Lid
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "petri_lid/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(0.0044 / 2.0, 0, 0));

    double approach = 0.06;
    double retreat = 0.06;

    double grasp_speed = 0.03;
    double grasp_force_scaling = 0.0;

    grasp_object.setupNoContact(*t2.stages(),          //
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
   * Replace Petri Lid
   */
  {
    std::string from = "petri_lid/insert/base/into";
    std::string to = "petri/insert/lid/from";

    auto to_offset = sodf::RPY(0, 0, 0);
    to_offset.pretranslate(Eigen::Vector3d(0, 0, 0));

    double pre_insert = 0.06;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.18;

    // double target_force = 5;
    // double error_scaling = 0.2;

    ungrasp_release_object.setupNoContact(*t2.stages(),                   //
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

  // /**
  //  * Open Gripper (Full)
  //  */
  // {
  //   mimik::task_builder::robotiq::gripper_2f140::openGripper(
  //       *t2.stages(), gripper_id.send_command, mimik::task_builder::robotiq::gripper_2f140::MAX_SPEED, 0.0);
  // }

  /**
   * Close Thermocycler
   */
  {
    biorad::thermocycler_t100::closeLid(*t2.stages(),                    //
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
    t2.add(std::move(stage));
  }

  /**
   * Grasp Stylus
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.08;
    double retreat = 0.15;

    double grasp_speed = 0.25;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t2.stages(),          //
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
   * Perform PCR Cycle:  PCR_Neq2X7_2min
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "thermocycler/touchscreen/center";

    // calibrate wrt touchscreen
    Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
    from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

    Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
    to_offset.translate(Eigen::Vector3d(0.005, 0, 0));

    double approach = 0.02;
    double retreat = 0.02;

    std::string end_state = "saved_protocols";

    std::vector<std::string> end_actions{ "main_folder",  //
                                          "file_1",       //
                                          "run",          //
                                          "volume",       //
                                          "two",          //
                                          "five",         //
                                          "ok",           //
                                          "ok_popup" };   //

    push_button.pushTouchscreenButtonSequence(*t2.stages(),      //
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
    mimik::task_builder::timeout::setTimeout(*t2.stages(), CONTROLLER_ID::TIMEOUT, 10800);
  }

  // /**
  //  * Put PCR to 4°C
  //  */
  // {
  //   std::string from = "stylus/insert/tip/into";
  //   std::string to = "thermocycler/touchscreen/center";

  //   // calibrate wrt touchscreen
  //   Eigen::Isometry3d from_offset = Eigen::Isometry3d::Identity();
  //   from_offset.pretranslate(Eigen::Vector3d(0, -0.0008, -0.0021));

  //   Eigen::Isometry3d to_offset = Eigen::Isometry3d::Identity();
  //   to_offset.translate(Eigen::Vector3d(0.005, 0, 0));

  //   double approach = 0.02;
  //   double retreat = 0.02;

  //   std::string end_state = "incubate_bloc_temperature_keyboard";

  //   std::vector<std::string> end_actions{ "four",             //
  //                                         "ok",               //
  //                                         "hold_time",        //
  //                                         "infinity",         //
  //                                         "ok",               //
  //                                         "lid_temperature",  //
  //                                         "off",              //
  //                                         "ok",               //
  //                                         "run" };            //

  //   push_button.pushTouchscreenButtonSequence(*t2.stages(),      //
  //                                             pilz_planner_lin,  //
  //                                             sodf_map,          //
  //                                             from,              //
  //                                             from_offset,       //
  //                                             to,                //
  //                                             to_offset,         //
  //                                             end_state,         //
  //                                             end_actions,       //
  //                                             approach,          //
  //                                             retreat);          //
  // }

  /**
   * Replace Stylus
   */
  {
    std::string from = "stylus/insert/tip/into";
    std::string to = "stylus_adapter/insert/stylus/tip/from";

    double pre_insert = 0.1;
    double insert = 0.015;
    double pre_retreat = insert;
    double retreat = 0.1;

    double target_force = 20;
    double error_scaling = 0.2;

    ungrasp_release_object.setupInContact(*t2.stages(),                   //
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
   * Open Thermocycler
   */
  {
    biorad::thermocycler_t100::openLid(*t2.stages(),                    //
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

    grasp_object.setupNoContact(*t2.stages(),          //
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
    t2.add(std::move(stage));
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
    joint.emplace("ur_wrist_3_joint", -M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t2.add(std::move(stage));
  }

  /**
   * Pipette 25 uL from sucrose loading dye to R_1..5
   */
  {
    for (std::size_t i = 0; i < 5; ++i)
    {
      forward_pipette_sequence.setup(*t2.stages(),                                               //
                                     pilz_planner_lin,                                           //
                                     sodf_map,                                                   //
                                     "pipette_tcp",                                              // insert_from
                                     "tip_D" + std::to_string(i + 1) + "/insert/head/top/from",  // insert_to
                                     "tip_D" + std::to_string(i + 1) + "/insert/tip/into",       // aspirate_from
                                     "tube_sld/container",                                       // aspirate_to
                                     "tip_D" + std::to_string(i + 1) + "/insert/tip/into",       // dispense_from
                                     "pcr/container/H" + std::to_string(i + 1),                  // dispense_to
                                     "tip_D" + std::to_string(i + 1) + "/insert/tip/into",       // eject_from
                                     "tip_bin/top",                                              // eject_to
                                     volume_offset_1st_stop,       // volume_offset_1st_stop
                                     25.0e-06,                     // aspirate volume
                                     0.001,                        // aspirate speed
                                     25.0e-06,                     // dispense volume
                                     0.001,                        // dispense speed
                                     10.0e-06,                     // mix dispense volume
                                     0.005,                        // mix dispense speed
                                     5,                            // mix dispense back and forth
                                     pipette_seq_tube_to_thermo);  // params
    }
  }

  /**
   * Put ladder + R_1..5 to electrophoresis Gel
   */
  {
    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D6/insert/head/top/from",   // insert_to
                                   "tip_D6/insert/tip/into",        // aspirate_from
                                   "tube_ladder/container",         // aspirate_to
                                   "tip_D6/insert/tip/into",        // dispense_from
                                   "electrophoresis/container/A1",  // dispense_to
                                   "tip_D6/insert/tip/into",        // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   5.0e-06,                         // volume
                                   0.0005,                          // speed
                                   pipette_seq_tube_to_gel);        // params

    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D7/insert/head/top/from",   // insert_to
                                   "tip_D7/insert/tip/into",        // aspirate_from
                                   "pcr/container/H1",              // aspirate_to
                                   "tip_D7/insert/tip/into",        // dispense_from
                                   "electrophoresis/container/B1",  // dispense_to
                                   "tip_D7/insert/tip/into",        // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   10.0e-06,                        // volume
                                   0.0005,                          // speed
                                   pipette_seq_thermo_to_gel);      // params

    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D8/insert/head/top/from",   // insert_to
                                   "tip_D8/insert/tip/into",        // aspirate_from
                                   "pcr/container/H2",              // aspirate_to
                                   "tip_D8/insert/tip/into",        // dispense_from
                                   "electrophoresis/container/C1",  // dispense_to
                                   "tip_D8/insert/tip/into",        // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   10.0e-06,                        // volume
                                   0.0005,                          // speed
                                   pipette_seq_thermo_to_gel);      // params

    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D9/insert/head/top/from",   // insert_to
                                   "tip_D9/insert/tip/into",        // aspirate_from
                                   "pcr/container/H3",              // aspirate_to
                                   "tip_D9/insert/tip/into",        // dispense_from
                                   "electrophoresis/container/D1",  // dispense_to
                                   "tip_D9/insert/tip/into",        // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   10.0e-06,                        // volume
                                   0.0005,                          // speed
                                   pipette_seq_thermo_to_gel);      // params

    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D10/insert/head/top/from",  // insert_to
                                   "tip_D10/insert/tip/into",       // aspirate_from
                                   "pcr/container/H4",              // aspirate_to
                                   "tip_D10/insert/tip/into",       // dispense_from
                                   "electrophoresis/container/E1",  // dispense_to
                                   "tip_D10/insert/tip/into",       // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   10.0e-06,                        // volume
                                   0.0005,                          // speed
                                   pipette_seq_thermo_to_gel);      // params

    forward_pipette_sequence.setup(*t2.stages(),                    //
                                   pilz_planner_lin,                //
                                   sodf_map,                        //
                                   "pipette_tcp",                   // insert_from
                                   "tip_D11/insert/head/top/from",  // insert_to
                                   "tip_D11/insert/tip/into",       // aspirate_from
                                   "pcr/container/H5",              // aspirate_to
                                   "tip_D11/insert/tip/into",       // dispense_from
                                   "electrophoresis/container/F1",  // dispense_to
                                   "tip_D11/insert/tip/into",       // eject_from
                                   "tip_bin/top",                   // eject_to
                                   0.0,                             // volume_offset_1st_stop
                                   10.0e-06,                        // volume
                                   0.0005,                          // speed
                                   pipette_seq_thermo_to_gel);      // params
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
    joint.emplace("ur_wrist_3_joint", M_PI);
    stage->setDirection(joint);
    stage->setGroup(MOVEIT_PLANNING::PIPETTE_GROUP);
    stage->setIKFrame(ROBOT_LINK::PIPETTE_TCP_LINK);

    stage->properties().set(property_name::CONTROLLER_ID, joint_position_id.controller);

    t2.add(std::move(stage));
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

    ungrasp_release_object.setupNoContact(*t2.stages(),                   //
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
   * Close Thermocycler
   */
  {
    biorad::thermocycler_t100::closeLid(*t2.stages(),                    //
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
    t2.add(std::move(stage));
  }

  /**
   * Grasp Stylus
   */
  {
    std::string from = ROBOT_LINK::GRIPPER_TCP_LINK;
    std::string to = "stylus/grasp/head";

    auto to_offset = sodf::RPY(M_PI, 0, 0);
    to_offset.translate(Eigen::Vector3d(-0.0125, 0, 0));

    double approach = 0.08;
    double retreat = 0.15;

    double grasp_speed = 0.25;
    double grasp_force_scaling = 1.0;

    grasp_object.setupNoContact(*t2.stages(),          //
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

  // /**
  //  * Pause the system
  //  */
  // {
  //   mimik::task_builder::pause::setPause(*t2.stages(), CONTROLLER_ID::PAUSE);
  // }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.y = -0.244268 - 0.0381396;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 0;
    twist.twist.angular.z = M_PI_2;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("stylus");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.x = 0.0174885 - -0.342901;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 0;
    twist.twist.angular.z = M_PI_2;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("stylus");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.z = 0.0657976 - 0.160013;
    twist.twist.angular.x = 0;
    twist.twist.angular.y = -1.2;
    twist.twist.angular.z = 0.0;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("stylus");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = ROBOT_LINK::GRIPPER_TCP_LINK;
    direction.vector.x = 0.02;
    direction.vector.y = 0.0;
    direction.vector.z = 0.0;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", pilz_planner_lin);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = ROBOT_LINK::GRIPPER_TCP_LINK;
    direction.vector.x = -0.02;
    direction.vector.y = 0.0;
    direction.vector.z = 0.0;
    stage->setDirection(direction);
    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame(ROBOT_LINK::GRIPPER_TCP_LINK);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.z = -(0.0657976 - 0.160013);
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 1.2;
    twist.twist.angular.z = 0.0;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("stylus");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", cartesian_path_twist);

    geometry_msgs::TwistStamped twist;
    twist.header.frame_id = "newport_tabletop";
    twist.twist.linear.x = -(0.0174885 - -0.342901);
    twist.twist.angular.x = 0;
    twist.twist.angular.y = 0;
    twist.twist.angular.z = -M_PI_2;
    stage->setDirection(twist);

    stage->setGroup(MOVEIT_PLANNING::GRIPPER_GROUP);
    stage->setIKFrame("stylus");

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_id.controller);
    t2.add(std::move(stage));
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
    double retreat = 0.1;

    double target_force = 20;
    double error_scaling = 0.2;

    ungrasp_release_object.setupInContact(*t2.stages(),                   //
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

  // ----
  try
  {
    if (!t2.plan(5))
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

  // ROS_INFO("Prepare Best Solution (Press ENTER)");
  // moveit_benchmark_suite::waitForKeyPress();

  // Run Task
  // --------
  planning_scene::PlanningSceneConstPtr end_scene2;

  // introspection needed to populate message
  moveit_task_constructor_msgs::Solution solution_msg2;
  start = std::chrono::high_resolution_clock::now();
  t2.solutions().front()->toMsg(solution_msg2, &t2.introspection());
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "toMsg = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

  start = std::chrono::high_resolution_clock::now();
  task_manager->setInitialPlanningScene(end_scene, pool_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "setInitialPlanningScene = "
            << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count() << std::endl;

  start = std::chrono::high_resolution_clock::now();
  task_manager->addSolution(solution_msg2, pool_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "addSolution = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count()
            << std::endl;

  start = std::chrono::high_resolution_clock::now();
  task_manager->executeSolution(pool_id, end_scene2, merge_controller_id);
  stop = std::chrono::high_resolution_clock::now();
  std::cout << "executeSolution = " << std::chrono::duration_cast<std::chrono::milliseconds>(stop - start).count()
            << std::endl;

  ROS_INFO("Waiting for shutdown (Press CTL-C to quit)");
  ros::waitForShutdown();
}
