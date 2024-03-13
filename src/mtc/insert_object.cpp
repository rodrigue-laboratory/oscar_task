
#include <mimik_task_space/mtc/insert_object.h>

// moveit_task_constructor
#include <moveit/task_constructor/solvers/joint_interpolation.h>
#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/generate_grasp_pose.h>
#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/move_to.h>
#include <moveit/task_constructor/stages/predicate_filter.h>
#include <moveit/task_constructor/solvers/pipeline_planner.h>
#include <moveit/task_constructor/stages/noop.h>

#include <moveit/planning_scene/planning_scene.h>

using namespace moveit::task_constructor;

namespace mtc {

constexpr char CONTROLLER_NAME_PROPERTY[] = "controller_name";

void insertObject(ContainerBase& mtc_container, moveit::task_constructor::Stage* monitoring_stage_ptr,
                  std::unique_ptr<moveit::task_constructor::ContainerBase> release_sequence_ptr,
                  const moveit::core::JointModelGroup& jmg, const std::string& stage_name,
                  const std::string& from_object_name, const std::string& to_object_name, const std::string& group_name,
                  const std::string& eef_name, const std::string& insertion_offset_link,
                  const Eigen::Isometry3d& insertion_offset, double angle_delta,
                  std::vector<std::pair<std::string, std::string>>& allow_collision_names,
                  std::vector<std::pair<std::string, std::string>>& attached_object_names,
                  const std::string& controller_name)

{
  // Remove subframe delimiter
  std::string delimiter = "/";

  std::string from_object_token = from_object_name.substr(0, from_object_name.find(delimiter));
  std::string to_object_token = to_object_name.substr(0, to_object_name.find(delimiter));

  ROS_ERROR_STREAM(from_object_token);
  ROS_ERROR_STREAM(to_object_token);

  // Prepare the planners
  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  // Serial Container
  auto serial = std::make_unique<moveit::task_constructor::SerialContainer>(stage_name);

  serial->setProperty("eef", eef_name);
  serial->setProperty("group", group_name);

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

  double x_offset_pre_insert = 0.010;

  Eigen::Isometry3d pre_insertion_offset = insertion_offset;
  pre_insertion_offset.translate(Eigen::Vector3d(x_offset_pre_insert, 0, 0));

  /////////////////////////////////////////////////////////////////////////////////
  // Check

  {
    auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("no-op");

    // If object_name is a robot link skip the filter, otherwise verify that the collision object is attached to the robot
    auto applicability_filter = std::make_unique<stages::PredicateFilter>("applicability test", std::move(stage));
    applicability_filter->setPredicate([from_object_name](const SolutionBase& s, std::string& comment) {
      // Object is a robot link
      if (s.start()->scene()->getCurrentState().getLinkModel(from_object_name))
        return true;

      // Object is an attached collision object
      if (!s.start()->scene()->getCurrentState().hasAttachedBody(from_object_name))
        return true;

      char msg[100];
      snprintf(msg, sizeof(msg), "'%s' object must be either a robot link or an attached collision object",
               from_object_name.c_str());

      comment = msg;
      return false;
    });
    serial->insert(std::move(applicability_filter));
  }

  // Approach object
  // ---------------
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("approach object", pilz_planner_lin);
    stage->properties().set("marker_ns", "approach_object");
    stage->properties().set("link", "pipette_tcp");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(approach_object_min_dist, approach_object_max_dist);

    stage->setIKFrame(Eigen::Isometry3d::Identity(), insertion_offset_link);

    // Set hand forward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = to_object_name;
    vec.vector.x = 1.0;
    stage->setDirection(vec);

    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);

    serial->insert(std::move(stage));
  }

  // Generate Insertion Pose
  // -------------------
  {
    // Sample grasp pose
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateInsertionPose>("generate insertion pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setObject(to_object_name);
    stage->setAngleDelta(angle_delta);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    moveit_msgs::RobotState pregrasp_state;
    pregrasp_state.is_diff = true;

    // stage->setPreGraspPose(pregrasp_state);

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("insert pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);

    // object is attached to robot, allow collision
    if (!jmg.hasLinkModel(from_object_token))
      wrapper->setIgnoreCollisions(true);

    wrapper->setIKFrame(pre_insertion_offset, insertion_offset_link);

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });
    serial->insert(std::move(wrapper));
  }

  // Allow Collision (hand object)
  // -----------------------------

  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");

    if (jmg.hasLinkModel(from_object_token))
      stage->allowCollisions(to_object_token, jmg, true);
    else
      stage->allowCollisions(from_object_token, to_object_token, true);

    // for (const auto& pair : allow_collision_names)
    //   stage->allowCollisions(pair.first, pair.second, true);

    serial->insert(std::move(stage));
  }

  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Insert object", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);
    stage->setGroup(group_name);

    stage->setIKFrame(Eigen::Isometry3d::Identity(), insertion_offset_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = insertion_offset_link;
    direction.vector.x = x_offset_pre_insert;
    stage->setDirection(direction);

    serial->insert(std::move(stage));
  }

  //

  // Attach Objects
  // --------------

  if (release_sequence_ptr)
  {
    serial->insert(std::move(release_sequence_ptr));

    // Detach object
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("detach object");

    // stage->detachObject(from_object_token, jmg);

    for (const auto& pair : attached_object_names)
      stage->detachObject(pair.first, pair.second);

    serial->insert(std::move(stage));
  }
  else
  {
    // Attach object to link
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");

    // stage->attachObject(to_object_token, from_object_name);

    for (const auto& pair : attached_object_names)
      stage->attachObject(pair.first, pair.second);

    serial->insert(std::move(stage));
  }

  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-lift)");

    if (!release_sequence_ptr)
    {
      for (const auto& pair : allow_collision_names)
        stage->allowCollisions(pair.first, pair.second, true);
    }

    serial->insert(std::move(stage));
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
    vec.header.frame_id = to_object_name;
    vec.vector.x = -1.0;
    stage->setDirection(vec);

    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);

    serial->insert(std::move(stage));
  }

  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (post-lift)");

    if (!release_sequence_ptr)
    {
      for (const auto& pair : allow_collision_names)
        stage->allowCollisions(pair.first, pair.second, false);
    }

    if (release_sequence_ptr && jmg.hasLinkModel(from_object_token))
      stage->allowCollisions(to_object_token, jmg, false);

    serial->insert(std::move(stage));
  }

  mtc_container.add(std::move(serial));
}

}  // namespace mtc
