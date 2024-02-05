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

using namespace moveit_benchmark_suite::mtc;

constexpr char CONFIG_PARAMETER[] = "config_file";
constexpr char VISUALIZE_PARAMETER[] = "visualize";

constexpr char ROBOT_POSITION_CONTROLLER_NAME[] = "pos_joint_traj_controller";
constexpr char GRIPPER_POSITION_CONTROLLER_NAME[] = "robotiq_2f140";  // Not really a controller !

struct RobotPositionController
{
  std::string name;
  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> ac;
  moveit_task_constructor_msgs::ExecuteTaskSolutionGoal goal;
};

struct GripperPositionController
{
  std::string name;
  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::GripperCommandAction>> ac;
  control_msgs::GripperCommandGoal goal;
};

using ControllerVariant = std::variant<RobotPositionController, GripperPositionController>;

// helper type for the visitor #4
template <class... Ts>
struct overloaded : Ts...
{
  using Ts::operator()...;
};
// explicit deduction guide (not needed as of C++20)
template <class... Ts>
overloaded(Ts...) -> overloaded<Ts...>;

void execute_pickplace(const std::vector<ControllerVariant>& controller_list, ros::ServiceClient& switch_controller,
                       std::set<std::string>& runing_controllers);
void fill_controller_list(const moveit_task_constructor_msgs::Solution& solution,
                          std::vector<ControllerVariant>& controller_var);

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

  PickPlaceBuilder builder;
  builder.buildQueries(filename);

  const std::vector<PickPlaceQueryPtr>& queries = builder.getQueries();
  moveit_benchmark_suite::mtc::PickPlaceQuery query = *queries[0];

  // modify the gap with robotiq
  double open_gap = query.parameters.hand_open_joint_pos;
  double close_gap = query.parameters.hand_close_joint_pos;

  double jpos_open = Robotiq2f140::gap_to_joint_pos(open_gap);
  double jpos_closed = Robotiq2f140::gap_to_joint_pos(close_gap);

  query.parameters.hand_open_joint_pos = jpos_open;
  query.parameters.hand_close_joint_pos = jpos_closed;

  // modifiy grasp transform wrt closed gripper
  double offset = Robotiq2f140::compute_tcp_frame_offset(close_gap);
  std::cout << offset << std::endl;
  query.parameters.grasp_frame_transform.pretranslate(Eigen::Vector3d(offset, 0, 0));

  auto pick_place_task = std::make_shared<moveit_benchmark_suite::mtc::PickPlaceTask>(query.task.name);

  moveit_benchmark_suite::tools::RVIZVisualization rviz;
  if (visualize)
    rviz.initialize(query.robot, query.scene);

  pick_place_task->loadParameters(query.parameters, query.task);

  auto msg = query.scene->getMessage();

  ryml::Tree t;
  ryml::NodeRef n = t.rootref();

  n << msg;

  moveit_benchmark_suite::IO::YAMLToFile(n, "salut.yaml");

  pick_place_task->init(query.scene->getScene());
  pick_place_task->pick();
  pick_place_task->place();

  bool plan_success = pick_place_task->plan();
  moveit_benchmark_suite::waitForKeyPress();

  if (!plan_success)
    return 0;

  // pick_place_task->execute();

  auto task = pick_place_task->getTask();

  moveit_task_constructor_msgs::Solution solution_msg;
  task->solutions().front()->toMsg(solution_msg);

  // solution->fillMessage(solution_msg, &task->introspection());

  std::vector<ControllerVariant> controller_list;
  fill_controller_list(solution_msg, controller_list);

  // get current active controllers
  controller_manager_msgs::ListControllers list_msg;
  if (!list_controllers.call(list_msg))
  {
    ROS_FATAL("Cannot list controllers");
    return 0;
  }

  std::set<std::string> ctrl_running_list;
  controller_manager_msgs::SwitchController switch_msg;

  for (const auto& ctrl : list_msg.response.controller)
  {
    if (ctrl.state.compare("running") == 0)
      ctrl_running_list.insert(ctrl.name);
  }

  // std::cout << list_msg.response << std::endl;

  // // stop all controllers
  // switch_msg.request.stop_controllers = ctrl_running_list;
  // switch_msg.request.strictness = switch_msg.request.STRICT;

  // if (!ctrl_manager_client.call(switch_msg))
  // {
  //   ROS_FATAL("Cannot switch controllers");
  //   return 0;
  // }

  execute_pickplace(controller_list, ctrl_manager_client, ctrl_running_list);

  // for (const auto& sub_traj : solution_msg.sub_trajectory)
  // {
  //   std::cout << "==========" << std::endl;
  //   std::cout << "stage_id: " << sub_traj.info.id << std::endl;

  //   auto props = sub_traj.info.properties;

  //   std::cout << "TRAJECTORY SIZE = " << sub_traj.trajectory.joint_trajectory.points.size() << std::endl;

  //   for (moveit_task_constructor_msgs::Property& p : props)
  //   {
  //     std::cout << "name: " << p.name << std::endl;
  //     std::cout << "type: " << p.type << std::endl;
  //     std::cout << "val : " << p.value << std::endl;
  //     std::cout << "---------" << std::endl;
  //   }
  // }
}

bool getPropertyNameIndex(const std::vector<moveit_task_constructor_msgs::Property>& properties,
                          const std::string& name, std::size_t& index)
{
  std::size_t counter = 0;
  for (const auto& property : properties)
  {
    if (property.name.compare(name) == 0)
    {
      index = counter;
      return true;
    }
    counter++;
  }

  index = 0;
  return false;
}

void execute_pickplace(const std::vector<ControllerVariant>& controller_list, ros::ServiceClient& switch_controller,
                       std::set<std::string>& runing_controllers)
{
  controller_manager_msgs::SwitchController switch_msg;
  std::string prev_controller_name = "";

  // visitor
  auto execute_ctrl = overloaded{
    [&](RobotPositionController& ctrl) {
      //
      std::cout << "name: " << ctrl.name << std::endl;
      std::cout << "waypoints: " << ctrl.goal.solution.sub_trajectory.front().trajectory.joint_trajectory.points.size()
                << std::endl;

      // start controller if inactive
      if (runing_controllers.find(ctrl.name) == runing_controllers.end())
      {
        std::cout << "switching controllers..." << std::endl;
        switch_msg.request.start_controllers = { ctrl.name };

        if (!prev_controller_name.empty())
          switch_msg.request.stop_controllers = { prev_controller_name };
        switch_msg.request.strictness = switch_msg.request.STRICT;

        if (!switch_controller.call(switch_msg))
        {
          ROS_FATAL("Cannot switch controllers");
          return false;
        }

        for (const auto& run : switch_msg.request.stop_controllers)
        {
          runing_controllers.erase(run);
        }
        for (const auto& run : switch_msg.request.start_controllers)
        {
          runing_controllers.insert(run);
        }

        prev_controller_name = ctrl.name;
      }

      std::cout << "waiting for action lib server" << std::endl;
      ctrl.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      ctrl.ac->sendGoal(ctrl.goal);
      ctrl.ac->waitForResult();

      if (ctrl.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(ctrl.ac->getState().toString());
        return false;
      }
      return true;
    },
    [](GripperPositionController& ctrl) {
      //
      std::cout << "name: " << ctrl.name << std::endl;
      std::cout << "goal:\n" << ctrl.goal << std::endl;
      std::cout << "target_position: " << ctrl.goal.command.position << std::endl;

      std::cout << "waiting for action lib server" << std::endl;
      ctrl.ac->waitForServer();
      std::cout << "sending goal" << std::endl;
      ctrl.ac->sendGoal(ctrl.goal);
      ctrl.ac->waitForResult();

      if (ctrl.ac->getState() != actionlib::SimpleClientGoalState::StateEnum::SUCCEEDED)
      {
        ROS_FATAL_STREAM(ctrl.ac->getState().toString());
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
  for (auto v : controller_list)
  {
    ++ctr;
    std::cout << "===" << std::endl;
    std::cout << "Execute controller " << ctr << " (PRESS ENTER)" << std::endl;
    moveit_benchmark_suite::waitForKeyPress();

    auto success = std::visit(execute_ctrl, v);
    if (!success)
      return;
  }
}

void fill_controller_list(const moveit_task_constructor_msgs::Solution& solution,
                          std::vector<ControllerVariant>& controller_var)
{
  // std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> robot_ac;
  // std::shared_ptr<actionlib::SimpleActionClient<control_msgs::GripperCommandAction>> gripper_ac;

  // for (const auto& sub_traj : solution.sub_trajectory)
  // {
  //   auto properties = sub_traj.info.properties;
  //   std::size_t index = 0;

  //   if (!getPropertyNameIndex(properties, "controller_name", index))
  //   {
  //     // continue if no trajectory
  //     if (sub_traj.trajectory.joint_trajectory.points.empty())
  //       continue;

  //     ROS_ERROR("Planning with trajectories not used");
  //     return;
  //   }

  //   std::string controller_name = properties[index].value;

  //   if (controller_name.compare(ROBOT_POSITION_CONTROLLER_NAME) == 0)
  //   {
  //     RobotPositionController ctrl;
  //     if (!robot_ac)
  //       robot_ac =
  //           std::make_shared<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>>(
  //               "execute_task_solution");

  //     ctrl.name = controller_name;
  //     ctrl.ac = robot_ac;

  //     // fill goal
  //     ctrl.goal.solution = solution;
  //     ctrl.goal.solution.sub_trajectory.clear();
  //     ctrl.goal.solution.sub_trajectory.push_back(sub_traj);

  //     // std::cout << sub_traj.trajectory.joint_trajectory << std::endl;

  //     controller_var.push_back(ctrl);
  //   }
  //   else if (controller_name.compare(GRIPPER_POSITION_CONTROLLER_NAME) == 0)
  //   {
  //     GripperPositionController ctrl;
  //     if (!gripper_ac)
  //       gripper_ac =
  //           std::make_shared<actionlib::SimpleActionClient<control_msgs::GripperCommandAction>>(controller_name);

  //     ctrl.name = controller_name;
  //     ctrl.ac = gripper_ac;

  //     // fill goal
  //     if (getPropertyNameIndex(properties, "controller_goal", index))
  //     {
  //       auto buf = properties[index].value;

  //       auto substr = ryml::to_substr(buf);
  //       ryml::Tree tree = ryml::parse_in_place(substr);
  //       ryml::NodeRef node = tree.rootref();

  //       control_msgs::GripperCommand gc;
  //       node >> ctrl.goal.command;
  //     }
  //     ctrl.goal.command.position = sub_traj.trajectory.joint_trajectory.points.back().positions.front();

  //     controller_var.push_back(ctrl);
  //   }
  //   else
  //   {
  //     ROS_WARN("unknown controller name: %s", controller_name.c_str());
  //     return;
  //   }
  // }
}
