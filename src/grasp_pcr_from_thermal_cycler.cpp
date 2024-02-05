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

#include <actionlib/client/simple_action_client.h>

#include <control_msgs/Robotiq2fGripperCommandGoal.h>
#include <control_msgs/Robotiq2fGripperCommandAction.h>

#include <controller_manager_msgs/SwitchController.h>
#include <controller_manager_msgs/ListControllers.h>

#include <moveit_benchmark_suite/io.h>
#include <moveit_benchmark_suite/planning.h>

#include <mimik_task_space/mtc/robotiq/mtc_gripper_2f140.h>
#include <mimik_task_space/mtc/biorad/mtc_thermal_cycler_t100.h>
#include <mimik_task_space/mtc/grasp_object.h>

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char SIMULATION_PARAMETER[] = "simulation";
constexpr char ARM_GROUP_NAME[] = "eef_gripper";

// Controller
constexpr char POS_JOINT_TRAJ_CONTROLLER_NAME[] = "pos_joint_traj_controller";
constexpr char GRIPPER_CONTROLLER_NAME[] = "gripper_controller";

// Action client
constexpr char MTC_ACTION_SERVER_NAME[] = "execute_task_solution";
constexpr char GRIPPER_ACTION_SERVER_NAME[] = "/robotiq/gripper";

struct RobotPositionControllerParams
{
  std::string stage_name;
  std::string controller_name;
  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> ac;
  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal goal;
};

struct GripperControllerParams
{
  std::string stage_name;
  std::string controller_name;
  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> ac;
  control_msgs::Robotiq2fGripperCommandGoal goal;
};

using ControllerVariant = std::variant<RobotPositionControllerParams, GripperControllerParams>;

// helper type for the visitor #4
template <class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};
// explicit deduction guide (not needed as of C++20)
template <class... Ts>
overloaded(Ts...) -> overloaded<Ts...>;

template <typename T>
bool getPropertyValue(const moveit::task_constructor::Stage& stage, const std::string name, T& value)
{
  bool success = false;
  uint32_t id = stage.introspectionId();

  try
  {
    value = stage.properties().get<T>(name);
    success = true;
  }
  catch (moveit::task_constructor::Property::undefined& e)
  {
    ROS_WARN_STREAM("Undefined property `" << e.name() << "` in stage: " << stage.name() << "( id = " << id << ")");
  }
  catch (moveit::task_constructor::Property::undeclared& e)
  {
    ROS_WARN_STREAM("Undeclared property `" << e.name() << "` in stage: " << stage.name() << " (id = " << id << ")");
  }
  catch (boost::bad_any_cast&)
  {
    ROS_WARN_STREAM("Bad anycast `" << name << "` in stage: " << stage.name() << " (id = " << id << ")");
  }

  return success;
}

void execute_task(ros::ServiceClient& ctrl_switch_service, std::set<std::string>& runing_controllers_set,
                  const std::vector<ControllerVariant>& controller_variants);

int main(int argc, char** argv)
{
  ros::init(argc, argv, "grasp_pcr_from_thermal_cycler");
  ros::NodeHandle nh, pnh("~");

  // Handle Task introspection requests from RViz & feedback during execution
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // Clients
  ros::ServiceClient ctrl_switch_service =
      nh.serviceClient<controller_manager_msgs::SwitchController>("/controller_manager/switch_controller");
  ros::ServiceClient ctrl_list_service =
      nh.serviceClient<controller_manager_msgs::ListControllers>("/controller_manager/list_controllers");

  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> robot_pos_ac;
  robot_pos_ac =
      std::make_shared<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>>(
          MTC_ACTION_SERVER_NAME);

  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> gripper_ac;
  gripper_ac = std::make_shared<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>>(
      GRIPPER_ACTION_SERVER_NAME);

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
  t.stages()->setName("Alpha1-Protocol");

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

  scene->getScene()->getCollisionObjectMsg(lids[0], "thermal_cycler_lid_closed");
  scene->getScene()->getCollisionObjectMsg(lids[1], "thermal_cycler_lid1_open");
  scene->getScene()->getCollisionObjectMsg(lids[2], "thermal_cycler_lid2_open");

  scene->removeCollisionObject("thermal_cycler_lid_closed");
  scene->removeCollisionObject("thermal_cycler_lid1_open");

  auto cartesian_interpolation = std::make_shared<solvers::CartesianPath>();

  if (simulation)
  {
    // Fixed state
    {
      auto fixed_state = std::make_unique<stages::FixedState>("fixed state");

      fixed_state->setIgnoreCollisions(true);
      fixed_state->setState(scene->getScene());
      stage_forward_ptr_ = fixed_state.get();  // Forward current_state on to grasp pose generator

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

  mtc::robotiq::gripper_2f140::moveToGap(*t.stages(), initial_state_ptr,
                                         "gripper MoveToGap" + std::to_string(pre_gap_size), GRIPPER_CONTROLLER_NAME,
                                         pre_gap_size, 0.0, 0.25, 1.0);

  {  // Move-to pre-grasp
    auto stage = std::make_unique<stages::Connect>(
        "move to pick", stages::Connect::GroupPlannerVector{ { ARM_GROUP_NAME, pilz_planner_ptp } });
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(Stage::PARENT);

    stage->setProperty("controller_name", POS_JOINT_TRAJ_CONTROLLER_NAME);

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

  mtc::graspObject(t, "grasp_object", object_name, object_grasp_link, object_grasp_offset, pre_gap_size, gap_size,
                   initial_state_ptr, allow_collision_names, attached_object_names, POS_JOINT_TRAJ_CONTROLLER_NAME);

  // mtc::biorad::thermal_cycler_t100::openLid(t, "thermal_cycler", lids, POS_JOINT_TRAJ_CONTROLLER_NAME);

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

  // Prepare controllers
  // -------------------
  std::vector<ControllerVariant> controller_variants;

  moveit_task_constructor_msgs::Solution solution_msg;

  std::cout << "solutions number = " << t.solutions().size() << std::endl;

  t.solutions().front()->toMsg(solution_msg, &t.introspection());  // introspection needed to populate message

  std::cout << "Sub Solutions" << std::endl;
  std::cout << "-------------" << std::endl;

  std::cout << "task_id = " << solution_msg.task_id << std::endl;

  for (const auto& sub_solution : solution_msg.sub_solution)
  {
    std::cout << "id = " << sub_solution.info.id << std::endl;
    std::cout << "stage_id = " << sub_solution.info.stage_id << std::endl;
  }
  std::cout << "-------------" << std::endl;

  planning_scene::PlanningScene start_scene(t.getRobotModel());
  start_scene.setPlanningSceneMsg(solution_msg.start_scene);

  for (const auto& sub_traj : solution_msg.sub_trajectory)
  {
    const std::string controller_name_property = "controller_name";
    uint32_t id = sub_traj.info.id;
    uint32_t stage_id = sub_traj.info.stage_id;

    std::cout << "==========" << std::endl;
    std::cout << "id: " << id << std::endl;
    std::cout << "stage_id: " << stage_id << std::endl;

    const Stage* stage = t.stages(stage_id - 1);

    if (!stage)
      continue;

    std::string stage_name = stage->name();
    std::cout << "stage_name: " << stage_name << std::endl;

    std::string controller_name;
    if (!getPropertyValue<std::string>(*stage, controller_name_property, controller_name))
    {
      continue;
    }

    std::cout << "controller_name: " << controller_name << std::endl;

    // Create full scene for this subtrajectory
    start_scene.setPlanningSceneDiffMsg(sub_traj.scene_diff);

    moveit_msgs::PlanningScene scene_msg;
    start_scene.getPlanningSceneMsg(scene_msg);

    start_scene.clearDiffs();  // remove diff, sub_trajectory is wrt. the start state

    // Fill Controllers Parameters
    if (controller_name.compare(POS_JOINT_TRAJ_CONTROLLER_NAME) == 0)
    {
      RobotPositionControllerParams params;
      params.ac = robot_pos_ac;
      params.stage_name = stage_name;
      params.controller_name = controller_name;
      params.goal.solution.task_id = solution_msg.task_id;
      params.goal.solution.start_scene = scene_msg;
      params.goal.solution.sub_trajectory.push_back(sub_traj);

      controller_variants.push_back(params);
    }
    else if (controller_name.compare(GRIPPER_CONTROLLER_NAME) == 0)
    {
      GripperControllerParams params;
      params.ac = gripper_ac;
      params.controller_name = controller_name;
      params.stage_name = stage_name;

      if (!getPropertyValue<control_msgs::Robotiq2fGripperCommand>(*stage, "controller_goal", params.goal.command))
        return -1;

      controller_variants.push_back(params);
    }
    else
    {
      ROS_ERROR_STREAM("Controller " << controller_name << " is not handeled");
      return -1;
    }
  }

  // Run Controllers
  // ---------------

  // get current active controllers
  controller_manager_msgs::ListControllers ctrl_list_msg;
  if (!ctrl_list_service.call(ctrl_list_msg))
  {
    ROS_FATAL("Cannot list controllers");
    return 0;
  }

  std::set<std::string> ctrl_running_set;
  controller_manager_msgs::SwitchController ctrl_switch_msg;

  for (const auto& ctrl : ctrl_list_msg.response.controller)
  {
    if (ctrl.state.compare("running") == 0)
      ctrl_running_set.insert(ctrl.name);
  }

  execute_task(ctrl_switch_service, ctrl_running_set, controller_variants);

  ros::waitForShutdown();
}

void execute_task(ros::ServiceClient& ctrl_switch_service, std::set<std::string>& runing_controllers_set,
                  const std::vector<ControllerVariant>& controller_variants)
{
  controller_manager_msgs::SwitchController ctrl_switch_msg;
  std::string prev_controller_name = "";

  // visitor
  auto print_info = overloaded{
    // Robot Position Control
    [&](RobotPositionControllerParams& params) {
      //
      std::cout << "stage_name: " << params.stage_name << std::endl;
      std::cout << "controller_name: " << params.controller_name << std::endl;
    },
    // Gripper
    [](GripperControllerParams& params) {
      //
      std::cout << "stage_name: " << params.stage_name << std::endl;
      std::cout << "controller_name: " << params.controller_name << std::endl;
    },
    [](auto) {},
  };

  // visitor
  auto execute_ctrl = overloaded{
    // Robot Position Control
    [&](RobotPositionControllerParams& params) {
      std::cout << "waypoints: "
                << params.goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size() << std::endl;

      // start controller if inactive
      if (runing_controllers_set.find(params.controller_name) == runing_controllers_set.end())
      {
        std::cout << "switching controllers..." << std::endl;
        ctrl_switch_msg.request.start_controllers = { params.controller_name };

        if (!prev_controller_name.empty())
          ctrl_switch_msg.request.stop_controllers = { prev_controller_name };
        ctrl_switch_msg.request.strictness = ctrl_switch_msg.request.STRICT;

        if (!ctrl_switch_service.call(ctrl_switch_msg))
        {
          ROS_FATAL("Cannot switch controllers");
          return false;
        }

        for (const auto& run : ctrl_switch_msg.request.stop_controllers)
        {
          runing_controllers_set.erase(run);
        }
        for (const auto& run : ctrl_switch_msg.request.start_controllers)
        {
          runing_controllers_set.insert(run);
        }

        prev_controller_name = params.controller_name;
      }

      std::cout << "waiting for action lib server" << std::endl;
      params.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      params.ac->sendGoal(params.goal);
      params.ac->waitForResult();

      if (params.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(params.ac->getState().toString());
        return false;
      }
      return true;
    },
    // Gripper
    // -------
    [](GripperControllerParams& params) {
      std::cout << "goal:\n" << params.goal << std::endl;
      std::cout << "gap_size = " << params.goal.command.gap_size << std::endl;
      std::cout << "gap_size_offset = " << params.goal.command.gap_size_offset << std::endl;
      std::cout << "speed = " << params.goal.command.speed << std::endl;
      std::cout << "effort_scaling = " << params.goal.command.effort_scaling << std::endl;

      std::cout << "waiting for action lib server" << std::endl;
      params.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      params.ac->sendGoal(params.goal);
      params.ac->waitForResult();

      if (params.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(params.ac->getState().toString());
        return false;
      }

      // Validate position
      auto result = params.ac->getResult();
      std::cout << "result" << std::endl;
      std::cout << "------" << std::endl;
      std::cout << "gap_size     = " << result->gap_size << std::endl;
      std::cout << "effort       = " << result->effort << std::endl;
      std::cout << "reached_goal = " << static_cast<bool>(result->reached_goal) << std::endl;
      std::cout << "stalled      = " << static_cast<bool>(result->stalled) << std::endl;

      // We should detect a grasped object
      if (params.goal.command.gap_size_offset)
      {
        if (!result->stalled)
        {
          ROS_ERROR("Gripper should have detected a grasped object");
          return false;
        }
      }

      // Validate end position
      if (!result->reached_goal)
      {
        double gap_error = params.goal.command.gap_size - result->gap_size;
        ROS_ERROR_STREAM("Target gap size is " << params.goal.command.gap_size << ". Current is " << result->gap_size
                                               << ". Error is " << gap_error << ".");
        return false;
      }

      return true;
    },
    [](auto) {
      ROS_ERROR("Type not know to visitor");
      return false;
    },
  };

  std::size_t ctr = 0;
  for (auto v : controller_variants)
  {
    ++ctr;
    std::cout << "==================" << std::endl;
    std::cout << "Execute controller " << ctr << " (PRESS ENTER)" << std::endl;

    std::visit(print_info, v);
    moveit_benchmark_suite::waitForKeyPress();

    auto success = std::visit(execute_ctrl, v);
    if (!success)
      return;
  }
}
