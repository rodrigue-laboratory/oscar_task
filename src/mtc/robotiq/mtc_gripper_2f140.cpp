
#include <mimik_task_space/mtc/robotiq/mtc_gripper_2f140.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>

// robotiq_2f_gripper_control
#include <robotiq_2f_gripper_control/conversion.h>

#include <control_msgs/Robotiq2fGripperCommand.h>
#include <moveit_msgs/RobotState.h>

namespace mtc {
namespace robotiq {
namespace gripper_2f140 {

constexpr char actuated_joint_name[] = "robotiq_2f140_left_outer_knuckle_joint";

constexpr double MIN_SPEED = 0.030;  // [m/s]
constexpr double MAX_SPEED = 0.250;  // [m/s]

constexpr double MIN_GAP_SIZE = 0.0;    // [m]
constexpr double MAX_GAP_SIZE = 0.140;  // [m]

namespace {

void fillTask(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
              const std::string& stage_name, const moveit_msgs::RobotState& robot_state,
              const std::string& controller_name, double gap_size, double gap_size_offset, double speed,
              double effort_scaling)
{
  auto joint_interpolation = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();

  auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>(stage_name, joint_interpolation);
  stage->setGroup("gripper");
  stage->setGoal(robot_state);

  // Set controller parameters into the PropertyMap
  control_msgs::Robotiq2fGripperCommand controller_goal;
  controller_goal.gap_size = gap_size;
  controller_goal.gap_size_offset = gap_size_offset;
  controller_goal.speed = speed;
  controller_goal.effort_scaling = effort_scaling;

  stage->properties().set("controller_name", controller_name);
  stage->properties().set("controller_goal", controller_goal);

  stage_ptr = stage.get();

  task.add(std::move(stage));
}

}  // namespace

void moveToJoint(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                 const std::string& stage_name, const moveit_msgs::RobotState& robot_state,
                 const std::string& controller_name, double speed, double effort_scaling)
{
  double gap_size = Robotiq2f140::joint_pos_to_gap(robot_state.joint_state.position.front());

  fillTask(task, stage_ptr, stage_name, robot_state, controller_name, gap_size, 0.0, speed, effort_scaling);
}

void moveToGap(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
               const std::string& stage_name, const std::string& controller_name, double gap_size,
               double gap_size_offset, double speed, double effort_scaling)
{
  double joint_position = Robotiq2f140::gap_to_joint_pos(gap_size);

  std::cout << "joint_position = " << joint_position << std::endl;

  moveit_msgs::RobotState robot_state;
  {  // Open Hand
    robot_state.is_diff = true;
    robot_state.joint_state.name.resize(1);
    robot_state.joint_state.name[0] = actuated_joint_name;
    robot_state.joint_state.position.resize(1);
    robot_state.joint_state.position[0] = joint_position;
  }

  fillTask(task, stage_ptr, "moveToGap " + std::to_string(gap_size), robot_state, controller_name, gap_size,
           gap_size_offset, speed, effort_scaling);
}

void closeGripper(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                  const std::string& controller_name, double speed, double effort_scaling)
{
  moveToGap(task, stage_ptr, "close gripper", controller_name, MIN_GAP_SIZE, 0.0, speed, effort_scaling);
}

void openGripper(moveit::task_constructor::ContainerBase& task, moveit::task_constructor::Stage*& stage_ptr,
                 const std::string& controller_name, double speed, double effort_scaling)
{
  moveToGap(task, stage_ptr, "open gripper", controller_name, MAX_GAP_SIZE, 0.0, speed, effort_scaling);
}

}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace mtc
