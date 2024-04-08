#include <mimik_task_space/mtc/mimik/mtc_pipette_p200.h>

#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/stages/noop.h>
#include <moveit/task_constructor/stages/compute_ik.h>

using namespace moveit::task_constructor;

namespace mtc {
namespace mimik {
namespace pipette_p200 {

constexpr char ARM_GROUP_NAME[] = "eef_pipette";
constexpr char PIPETTE_EEF_LINK[] = "pipette_tcp";

constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";
constexpr char CONTROLLER_GOAL_NAME_PROPERTY[] = "controller_goal";

constexpr double APPROACH_OBJECT_MIN_DIST = 0.02;
constexpr double APPROACH_OBJECT_MAX_DIST = 0.1;

void aspirateVolume(ContainerBase& mtc_container, moveit::task_constructor::Stage* monitoring_stage,
                    const std::string& stage_name, const std::string& robot_controller_name,
                    const std::string& tool_controller_name, const std::string& from_object_name,
                    const std::string& to_object_name, double offset_position, double tool_volume, double tool_speed,
                    std::size_t tool_back_and_forth)
{
  // Prepare the planners
  auto pilz_planner_ptp = std::make_shared<solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_ptp->setPlannerId("PTP");
  pilz_planner_ptp->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_ptp->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_lin = std::make_shared<solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  auto pilz_planner_circ = std::make_shared<solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_circ->setPlannerId("CIRC");
  pilz_planner_circ->setProperty("max_velocity_scaling_factor", 0.05);
  pilz_planner_circ->setProperty("max_acceleration_scaling_factor", 0.25);

  // aspirate volume as a serial sequence
  auto serial = std::make_unique<SerialContainer>(stage_name);
  serial->setProperty("eef", "gripper");
  serial->setProperty("group", ARM_GROUP_NAME);

  {
    auto stage = std::make_unique<stages::MoveRelative>("approach object", pilz_planner_lin);
    stage->properties().set("marker_ns", "approach_object");
    stage->properties().set("link", PIPETTE_EEF_LINK);
    stage->properties().configureInitFrom(Stage::PARENT, { "group" });
    stage->setMinMaxDistance(APPROACH_OBJECT_MIN_DIST, APPROACH_OBJECT_MAX_DIST);

    // Set hand forward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = PIPETTE_EEF_LINK;
    vec.vector.x = 1.0;
    stage->setDirection(vec);
    serial->insert(std::move(stage));
  }

  {
    // Sample grasp pose

    moveit_msgs::RobotState pre_grasp_state;

    auto stage = std::make_unique<stages::GenerateGraspPose>("generate grasp pose");
    stage->properties().configureInitFrom(Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");
    stage->setPreGraspPose(pre_grasp_state);
    stage->setObject(from_object_name);
    stage->setAngleDelta(M_PI / 12);
    stage->setMonitoredStage(monitoring_stage);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    // Compute IK
    geometry_msgs::PoseStamped pose_offset;
    pose_offset.header.frame_id = from_object_name;
    pose_offset.pose.position.x = offset_position;
    pose_offset.pose.position.y = 0;
    pose_offset.pose.position.z = 0;
    pose_offset.pose.orientation.x = 0;
    pose_offset.pose.orientation.y = 0;
    pose_offset.pose.orientation.z = 0;
    pose_offset.pose.orientation.w = 1;

    auto wrapper = std::make_unique<stages::ComputeIK>("grasp pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);
    wrapper->setIKFrame(pose_offset);
    wrapper->properties().configureInitFrom(Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(Stage::INTERFACE, { "target_pose" });
    serial->insert(std::move(wrapper));
  }

  {
    tool::aspirateVolume(*serial, "aspirate volume", tool_controller_name, tool_volume, tool_speed, tool_back_and_forth);
  }

  {
    // retract
  }

  mtc_container.add(std::move(serial));
}

namespace tool {

void setCommand(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                const std::string& controller_name, const ros_robotic_tools::PipetteCommand& command)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>(stage_name);

  stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);
  stage->setProperty(CONTROLLER_GOAL_NAME_PROPERTY, command);

  container.add(std::move(stage));
}

void aspirateVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_ASPIRATE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  setCommand(container, stage_name, controller_name, command);
}

void dispenseVolume(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                    const std::string& controller_name, double volume, double speed, std::size_t back_and_forth)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_DISPENSE;
  command.velocity = speed;
  command.volume = volume;
  command.back_and_forth = back_and_forth;

  setCommand(container, stage_name, controller_name, command);
}

void ejectTip(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
              const std::string& controller_name, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_EJECT;
  command.velocity = speed;

  setCommand(container, stage_name, controller_name, command);
}

void moveToFirstStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                     const std::string& controller_name, double speed, double upward_volume_offset)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_1ST_STOP;
  command.velocity = speed;
  command.volume = upward_volume_offset;

  setCommand(container, stage_name, controller_name, command);
}

void moveToSecondStop(moveit::task_constructor::ContainerBase& container, const std::string& stage_name,
                      const std::string& controller_name, double speed)
{
  ros_robotic_tools::PipetteCommand command;
  command.action = command.ACTION_MOVE_TO_1ST_STOP;
  command.velocity = speed;

  setCommand(container, stage_name, controller_name, command);
}
}  // namespace tool
}  // namespace pipette_p200
}  // namespace mimik
}  // namespace mtc
