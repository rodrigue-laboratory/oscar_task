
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
                  const Eigen::Isometry3d& insertion_offset, double angle_delta, double pre_insert_distance,
                  std::vector<std::pair<std::string, std::string>>& allow_collision_names,
                  std::vector<std::pair<std::string, std::string>>& attached_object_names,
                  const std::string& controller_name)

{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object_name.substr(0, from_object_name.find(delimiter));
  std::string to_object_token = to_object_name.substr(0, to_object_name.find(delimiter));

  // Solvers TODO expose eventually
  auto pilz_planner_lin =
      std::make_shared<moveit::task_constructor::solvers::PipelinePlanner>("pilz_industrial_motion_planner");
  pilz_planner_lin->setPlannerId("LIN");
  pilz_planner_lin->setProperty("max_velocity_scaling_factor", 0.1);
  pilz_planner_lin->setProperty("max_acceleration_scaling_factor", 0.25);

  double approach_object_min_dist = 0.09;
  double approach_object_max_dist = 0.1;

  double lift_object_min_dist = 0.06;
  double lift_object_max_dist = 0.1;

  Eigen::Isometry3d pre_insertion_offset = insertion_offset;
  pre_insertion_offset.translate(Eigen::Vector3d(pre_insert_distance, 0, 0));

  /**
   * Serial Container
   */
  auto sc = std::make_unique<moveit::task_constructor::SerialContainer>(stage_name);

  sc->setProperty("eef", eef_name);
  sc->setProperty("group", group_name);

  /**
   * Assertion
   *
   * Parameter `from_object_name` MUST be a robot link or an attached collision object.
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("assertion");

    auto applicability_filter = std::make_unique<stages::PredicateFilter>("applicability test", std::move(stage));
    applicability_filter->setPredicate(
        [from_object_name, from_object_token](const SolutionBase& s, std::string& comment) {
          // Object is a robot link
          if (s.start()->scene()->getCurrentState().getLinkModel(from_object_token))
            return true;

          // Object is an attached collision object
          if (s.start()->scene()->getCurrentState().hasAttachedBody(from_object_token))
            return true;

          char msg[100];
          snprintf(msg, sizeof(msg), "'%s' object must be either a robot link or an attached collision object",
                   from_object_name.c_str());

          comment = msg;
          return false;
        });

    sc->insert(std::move(applicability_filter));
  }

  /**
   * Move To Approach
   */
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

    sc->insert(std::move(stage));
  }

  /**
   * Generate Insertion Poses
   */
  {
    // Sample insertion pose
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateInsertionPose>("generate insertion pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setObject(to_object_name);
    stage->setAngleDelta(angle_delta);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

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
    sc->insert(std::move(wrapper));
  }

  /**
   * Allow Collision (Pre-Insert)
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");

    if (jmg.hasLinkModel(from_object_token))
      stage->allowCollisions(to_object_token, jmg, true);
    else
      stage->allowCollisions(from_object_token, to_object_token, true);

    sc->insert(std::move(stage));
  }

  /**
   * Move To Insertion
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("insert object", pilz_planner_lin);
    stage->setProperty(CONTROLLER_NAME_PROPERTY, controller_name);
    stage->setGroup(group_name);

    stage->setIKFrame(Eigen::Isometry3d::Identity(), insertion_offset_link);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = insertion_offset_link;
    direction.vector.x = pre_insert_distance;
    stage->setDirection(direction);

    sc->insert(std::move(stage));
  }

  /**
   * Release Sequence + Detach Object
   */
  if (release_sequence_ptr)
  {
    // Release sequence
    sc->insert(std::move(release_sequence_ptr));

    // Detach object
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("detach object");

    for (const auto& pair : attached_object_names)
      stage->detachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }
  /**
   * Attach Object
   *
   * If a release sequence has NOT been given.
   */
  else
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");

    for (const auto& pair : attached_object_names)
      stage->attachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Allow Collision (Pre-Lift)
   */
  if (!release_sequence_ptr)
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-lift)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, true);

    sc->insert(std::move(stage));
  }

  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", pilz_planner_lin);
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

    sc->insert(std::move(stage));
  }

  /**
   * Disallow Collision
   */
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

    sc->insert(std::move(stage));
  }

  mtc_container.add(std::move(sc));
}

}  // namespace mtc
