
#include <mimik_task_space/mtc/grasp_object.h>

#include <mimik_task_space/mtc/robotiq/mtc_gripper_2f140.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>

// robotiq_2f_gripper_control
#include <robotiq_2f_gripper_control/conversion.h>

#include <control_msgs/Robotiq2fGripperCommand.h>
#include <moveit_msgs/RobotState.h>

namespace mtc {

constexpr char actuated_joint_name[] = "robotiq_2f140_left_outer_knuckle_joint";

constexpr char ARM_GROUP_NAME[] = "eef_gripper";
constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";

constexpr char GRIPPER_EEF_LINK[] = "robotiq_2f140_tcp";

constexpr double MIN_SPEED = 0.030;  // [m/s]
constexpr double MAX_SPEED = 0.250;  // [m/s]

constexpr double MIN_GAP_SIZE = 0.0;    // [m]
constexpr double MAX_GAP_SIZE = 0.140;  // [m]

void graspObject(moveit::task_constructor::Task& task, const std::string& stage_name, const std::string& object_name,
                 const std::string& object_grasp_link, const Eigen::Isometry3d& object_grasp_offset,
                 double pre_gap_size, double gap_size, moveit::task_constructor::Stage* initial_state_ptr,
                 double angle_delta,  //
                 std::vector<std::pair<std::string, std::string>>& allow_collision_names,
                 std::set<std::string>& attached_object_names, const std::string& controller_name)

{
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

  // Serial Container
  auto grasp = std::make_unique<moveit::task_constructor::SerialContainer>("pick object:");

  grasp->setProperty("eef", "gripper");
  grasp->setProperty("group", ARM_GROUP_NAME);

  // t.properties().exposeTo(grasp->properties(), { "eef", "hand", "group", "ik_frame" });
  // grasp->properties().configureInitFrom(Stage::PARENT, { "eef", "hand", "group", "ik_frame" });

  // # Planning group and link names
  // arm_group_name: "panda_arm"
  // eef_name: "hand"
  // hand_group_name: "hand"
  // hand_frame: "panda_link8"
  double approach_object_min_dist = 0.01;
  double approach_object_max_dist = 0.05;

  double lift_object_min_dist = 0.06;
  double lift_object_max_dist = 0.1;

  // Approach object
  // ---------------
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("approach object", pilz_planner_lin);
    stage->properties().set("marker_ns", "approach_object");
    stage->properties().set("link", "robotiq_2f140_tcp");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(approach_object_min_dist, approach_object_max_dist);

    // Set hand forward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = object_name;
    vec.vector.x = 1.0;
    stage->setDirection(vec);

    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);

    grasp->insert(std::move(stage));
  }

  double joint_position = Robotiq2f140::gap_to_joint_pos(pre_gap_size);
  std::cout << "grasp object joint_position = " << joint_position << std::endl;

  moveit_msgs::RobotState pregrasp_state;
  pregrasp_state.is_diff = true;
  pregrasp_state.joint_state.name.resize(1);
  pregrasp_state.joint_state.name[0] = actuated_joint_name;
  pregrasp_state.joint_state.position.resize(1);
  pregrasp_state.joint_state.position[0] = joint_position;

  // Generate Grasp Pose
  // -------------------
  {
    // Sample grasp pose
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateGraspPose>("generate grasp pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setPreGraspPose(pregrasp_state);
    stage->setObject(object_name);
    stage->setAngleDelta(angle_delta);
    stage->setRotationAxis(Eigen::Vector3d::UnitX());
    stage->setMonitoredStage(initial_state_ptr);  // hook into successful initial-phase solutions

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("grasp pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1.0);
    wrapper->setMinSolutionDistance(1.0);

    // Eigen::Isometry3d pose;
    // pose.translation() = Eigen::Vector3d(0, 0, -0.00585);

    wrapper->setIKFrame(object_grasp_offset, object_grasp_link);

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });
    grasp->insert(std::move(wrapper));
  }

  // Allow Collision (hand object)
  // -----------------------------

  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (hand,object)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, true);

    grasp->insert(std::move(stage));
  }

  // Close hand
  // ----------

  // moveit::task_constructor::ContainerBase* c = grasp.get();

  mtc::robotiq::gripper_2f140::moveToGap(*grasp.get(), initial_state_ptr, "grasping object", "gripper_controller",
                                         gap_size, 1, 0.25, 1.0);

  // Attach Objects
  // --------------
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");
    for (const auto& name : attached_object_names)
      stage->attachObject(name, "robotiq_2f140_tcp");

    grasp->insert(std::move(stage));
  }

  // Lift object
  // -----------
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift object", pilz_planner_lin);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(lift_object_min_dist, lift_object_max_dist);
    stage->setIKFrame("robotiq_2f140_tcp");
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = object_name;
    vec.vector.x = -1.0;
    stage->setDirection(vec);

    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);

    grasp->insert(std::move(stage));
  }

  task.add(std::move(grasp));
}

}  // namespace mtc
