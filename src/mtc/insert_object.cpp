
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

#include <mimik_task_space/mtc/approach_retreat.h>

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

  /**
   * Serial Container
   */
  auto sc = std::make_unique<moveit::task_constructor::SerialContainer>(stage_name);

  sc->setProperty("eef", eef_name);
  sc->setProperty("group", group_name);

  /**
   * Approach Task
   */
  {
    /**
     * Allow Collision (Pre-Insert)
     */
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");
    {
      if (jmg.hasLinkModel(from_object_token))
        stage->allowCollisions(to_object_token, jmg, true);
      else
        stage->allowCollisions(from_object_token, to_object_token, true);
    }

    auto pre_approach_property_cb = [controller_name](PropertyMap& p) {
      p.set(CONTROLLER_NAME_PROPERTY, controller_name);
    };

    mtc::approach(*sc.get(),                      //
                  monitoring_stage_ptr,           //
                  std::move(stage),               //
                  pilz_planner_lin,               //
                  stage_name,                     //
                  group_name,                     //
                  eef_name,                       //
                  from_object_name,               //
                  to_object_name,                 //
                  Eigen::Isometry3d::Identity(),  //
                  angle_delta,                    //
                  pre_insert_distance,            //
                  approach_object_min_dist,       //
                  approach_object_max_dist,       //
                  pre_approach_property_cb,       //
                  pre_approach_property_cb);      //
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
