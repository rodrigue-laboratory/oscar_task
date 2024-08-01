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

  geometry_msgs::InertiaStamped current_inertia;
  current_inertia.header.frame_id = "ur3_tool0";
  // current_inertia.inertia.m = 2.326725;
  current_inertia.inertia.m = 2.45;
  current_inertia.inertia.com.x = -0.028326;
  current_inertia.inertia.com.y = -0.00211;
  current_inertia.inertia.com.z = 0.0919603;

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

  auto callbacks = manager->generateCallbacks(task);

  // run task
  manager->execute(callbacks);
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

  // Thermocycler
  sodf::ObjectPtr thermocycler;
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(0.1129 - 0.0508, 0.2921 + 0.0508, 0);
    // frame.p = KDL::Vector(0.1129, 0.2667, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop");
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

      double volume = 7e-06;
      double si_volume = volume * 0.001;
      container->addVolume(si_volume);
    }

    // Reaction 2
    {
      auto container = pcr->getElement<sodf::elements::Container>("container/E1");
      if (!container)
        throw std::runtime_error("Cannot find element ");

      double volume = 4e-06;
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
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = sodf::geometry::Transform(frame, "", "newport_tabletop/insert/LL27/from");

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
  }

  // Tip Rack Adapter
  sodf::ObjectPtr tip_rack_adapter;
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(-0.1905 - 0.0508, 0.2921 + 0.0508, 0);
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
    frame.p = KDL::Vector(-0.2921 - 0.0508, -0.0127 + 0.0508, 0);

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

  // Tube Dpnl
  sodf::ObjectPtr tube_dpnl;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_dpnl/insert/into", "tube_rack_frozen/container/A1");

    tube_dpnl = createAxygenMicroTube1p7mL("tube_dpnl", tf);
    object_map.insert({ tube_dpnl->id(), tube_dpnl });
    sodfToMoveit(tube_dpnl, object_map, collision_objects);

    // Add 20uL
    auto container = tube_dpnl->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 20e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube 2xmix
  sodf::ObjectPtr tube_2xmix;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_2xmix/insert/into", "tube_rack_frozen/container/A2");

    tube_2xmix = createAxygenMicroTube1p7mL("tube_2xmix", tf);
    object_map.insert({ tube_2xmix->id(), tube_2xmix });
    sodfToMoveit(tube_2xmix, object_map, collision_objects);

    // Add 50uL
    auto container = tube_2xmix->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 50e-06;

    double si_volume = volume * 0.001;
    container->addVolume(si_volume);
  }

  // Tube MM294
  sodf::ObjectPtr tube_MM294;
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, 0, 0);

    auto tf = sodf::geometry::Transform(frame, "tube_MM294/insert/into", "tube_rack_frozen/container/A1");

    tube_MM294 = createAxygenMicroTube1p7mL("tube_MM294", tf);
    object_map.insert({ tube_MM294->id(), tube_MM294 });
    sodfToMoveit(tube_MM294, object_map, collision_objects);

    // Add 150uL
    auto container = tube_MM294->getElement<sodf::elements::Container>("container");
    if (!container)
      throw std::runtime_error("Cannot find element ");

    double volume = 150e-06;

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

    double volume = 500e-06;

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
      monitoring_stage_ptr = stage.get();  // Forward current_state on to grasp pose generator

      t.add(std::move(stage));
    }
  }

  else
  {
    // Current State
    {
      auto current_state = std::make_unique<stages::CurrentState>("current state");

      t.add(std::move(current_state));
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
  const double volume_offset_1st_stop = 30e-06;  // 30 uL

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
      .aggressiveness_scale = 0.4,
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
      .target_force = 5.5,
      .aggressiveness_scale = 0.4,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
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
      .aggressiveness_scale = 0.4,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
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
      .aggressiveness_scale = 0.4,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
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
      .aggressiveness_scale = 0.4,
    },
    .aspirate_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
      .aggressiveness_scale = 0.4,
    },
    .dispense_contact_criteria = {
      .min_distance_above_bottom = 0.005,
      .min_distance_below_liquid = 0.005,
    },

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
