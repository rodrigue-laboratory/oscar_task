
#include <mimik/task_builder/tool/robotiq_gripper_2f140.h>
#include <mimik/task_builder/property_names.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>

// robotiq_2f_gripper_control
#include <robotiq_2f_gripper_control/conversion.h>

#include <control_msgs/Robotiq2fGripperCommand.h>
#include <moveit_msgs/RobotState.h>

namespace mimik {
namespace task_builder {
namespace robotiq {
namespace gripper_2f140 {

constexpr char actuated_joint_name[] = "robotiq_2f140_left_outer_knuckle_joint";

constexpr double MIN_SPEED = 0.030;  // [m/s]
constexpr double MAX_SPEED = 0.250;  // [m/s]

constexpr double MIN_GAP_SIZE = 0.0;    // [m]
constexpr double MAX_GAP_SIZE = 0.140;  // [m]

namespace {

moveit::task_constructor::Stage::pointer createStage(const std::string& stage_name,
                                                     const moveit_msgs::RobotState& robot_state,
                                                     const std::string& controller_id, double gap_size,
                                                     double gap_size_offset, double speed, double effort_scaling)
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

  stage->properties().set(property_name::CONTROLLER_ID, controller_id);
  stage->properties().set(property_name::CONTROLLER_GOAL, controller_goal);

  return stage;
}

}  // namespace

moveit::task_constructor::Stage::pointer moveToJoint(const std::string& stage_name,
                                                     const moveit_msgs::RobotState& robot_state,
                                                     const std::string& controller_id, double speed,
                                                     double effort_scaling)
{
  double gap_size = Robotiq2f140::joint_pos_to_gap(robot_state.joint_state.position.front());

  return createStage(stage_name, robot_state, controller_id, gap_size, 0.0, speed, effort_scaling);
}

void moveToJoint(moveit::task_constructor::ContainerBase& task, const std::string& stage_name,
                 const moveit_msgs::RobotState& robot_state, const std::string& controller_id, double speed,
                 double effort_scaling)
{
  auto stage = moveToJoint(stage_name, robot_state, controller_id, speed, effort_scaling);
  task.add(std::move(stage));
}

moveit::task_constructor::Stage::pointer moveToGap(const std::string& stage_name, const std::string& controller_id,
                                                   double gap_size, double gap_size_offset, double speed,
                                                   double effort_scaling)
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

  return createStage("moveToGap " + std::to_string(gap_size), robot_state, controller_id, gap_size, gap_size_offset,
                     speed, effort_scaling);
}

void moveToGap(moveit::task_constructor::ContainerBase& task, const std::string& stage_name,
               const std::string& controller_id, double gap_size, double gap_size_offset, double speed,
               double effort_scaling)
{
  auto stage = moveToGap("moveToGap " + std::to_string(gap_size), controller_id, gap_size, gap_size_offset, speed,
                         effort_scaling);
  task.add(std::move(stage));
}

moveit::task_constructor::Stage::pointer closeGripper(const std::string& controller_id, double speed,
                                                      double effort_scaling)
{
  return moveToGap("close gripper", controller_id, MIN_GAP_SIZE, 0.0, speed, effort_scaling);
}

void closeGripper(moveit::task_constructor::ContainerBase& task, const std::string& controller_id, double speed,
                  double effort_scaling)
{
  auto stage = moveToGap("close gripper", controller_id, MIN_GAP_SIZE, 0.0, speed, effort_scaling);

  task.add(std::move(stage));
}

moveit::task_constructor::Stage::pointer openGripper(const std::string& controller_id, double speed,
                                                     double effort_scaling)
{
  return moveToGap("open gripper", controller_id, MAX_GAP_SIZE, 0.0, speed, effort_scaling);
}

void openGripper(moveit::task_constructor::ContainerBase& task, const std::string& controller_id, double speed,
                 double effort_scaling)
{
  auto stage = moveToGap("open gripper", controller_id, MAX_GAP_SIZE, 0.0, speed, effort_scaling);

  task.add(std::move(stage));
}

}  // namespace gripper_2f140
}  // namespace robotiq
}  // namespace task_builder
}  // namespace mimik
