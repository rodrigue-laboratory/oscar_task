#ifndef CONTROLLERS_H_
#define CONTROLLERS_H_

// ROS
#include <ros/ros.h>

// control_msgs
#include <control_msgs/Robotiq2fGripperCommandGoal.h>
#include <control_msgs/Robotiq2fGripperCommandAction.h>

// Action Lib
#include <actionlib/client/simple_action_client.h>

// Moveit Task Constructor
#include <moveit/task_constructor/task.h>
#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

namespace mtc {

// Overload pattern for std::variant (c++17)
// https://www.cppstories.com/2019/02/2lines3featuresoverload.html/
template <class... Ts>
struct overload : Ts...
{
  using Ts::operator()...;
};
// explicit deduction guide (not needed as of C++20)
template <class... Ts>
overload(Ts...) -> overload<Ts...>;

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

bool fill_controller_parameters(moveit::task_constructor::Task& task,
                                std::vector<ControllerVariant>& controller_variants);

bool execute_task(ros::NodeHandle& nh, const std::vector<ControllerVariant>& controller_variants);

}  // namespace mtc

/* #include <mimik_task_space/mtc/controllers_impl.h> */

#endif  // CONTROLLERS_H_
