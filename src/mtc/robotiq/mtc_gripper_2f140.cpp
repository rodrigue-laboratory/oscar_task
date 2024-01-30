
#include <mimik_task_space/mtc/robotiq/mtc_gripper_2f140.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>

// robotiq_2f_gripper_control
#include <robotiq_2f_gripper_control/utils.h>

#include <control_msgs/GripperCommand.h>
#include <moveit_msgs/RobotState.h>

namespace mtc {
namespace robotiq {
namespace gripper_2f140 {

constexpr char actuated_joint_name[] = "robotiq_2f140_left_outer_knuckle_joint";

void moveTo(moveit::task_constructor::Task& task, const std::string& stage_name,
            const moveit_msgs::RobotState& robot_state, const std::string& controller_name)
{
  auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();

  auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>(stage_name, joint_interpolation);
  stage->setGroup("gripper");
  stage->setGoal(robot_state);

  // Set controller parameters into the PropertyMap
  control_msgs::GripperCommand controller_goal;
  controller_goal.max_effort = 100;
  controller_goal.position = robot_state.joint_state.position.front();

  stage->setProperty("controller_name", controller_name);
  stage->setProperty("controller_goal", controller_goal);

  // stage_forward_ptr_ = stage.get();  // Forward current_state on to grasp pose generator
  task.add(std::move(stage));
}

void moveToGap(moveit::task_constructor::Task& task, double gap, const std::string& controller_name)
{
  double joint_position = Robotiq2f140::gap_to_joint_pos(gap);

  moveit_msgs::RobotState robot_state;
  {  // Open Hand
    robot_state.is_diff = true;
    robot_state.joint_state.name.resize(1);
    robot_state.joint_state.name[0] = actuated_joint_name;
    robot_state.joint_state.position.resize(1);
    robot_state.joint_state.position[0] = joint_position;
  }

  moveTo(task, "moveToGap " + std::to_string(gap), robot_state, controller_name);
}

void closeGripper(moveit::task_constructor::Task& task, const std::string& controller_name)
{
  moveit_msgs::RobotState robot_state;
  {  // Open Hand
    robot_state.is_diff = true;
    robot_state.joint_state.name.resize(1);
    robot_state.joint_state.name[0] = actuated_joint_name;
    robot_state.joint_state.position.resize(1);
    robot_state.joint_state.position[0] = 0.792;
  }

  moveTo(task, "close gripper", robot_state, controller_name);
}

void openGripper(moveit::task_constructor::Task& task, const std::string& controller_name)
{
  moveit_msgs::RobotState robot_state;
  {  // Open Hand
    robot_state.is_diff = true;
    robot_state.joint_state.name.resize(1);
    robot_state.joint_state.position.resize(1);
    robot_state.joint_state.name[0] = actuated_joint_name;
    robot_state.joint_state.position[0] = 0.0;
  }

  moveTo(task, "open gripper", robot_state, controller_name);
}

}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace mtc
