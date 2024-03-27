
#include <mimik_task_space/mtc/approach_retreat.h>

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

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::Stage* monitoring_stage_ptr,          //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& object_offset,                         //
              double angle_delta,                                             //
              double approach_min_distance,                                   //
              double approach_max_distance,                                   //
              const StageCallback& approach_stage_cb)                         //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

  /**
   * Assertion
   *
   * Parameter `from_object_name` MUST be a robot link or an attached collision object.
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::NoOp>("assertion");

    auto applicability_filter = std::make_unique<stages::PredicateFilter>("applicability test", std::move(stage));
    applicability_filter->setPredicate([from_object, from_object_token](const SolutionBase& s, std::string& comment) {
      // Object is a robot link
      if (s.start()->scene()->getCurrentState().getLinkModel(from_object_token))
        return true;

      // Object is an attached collision object
      if (s.start()->scene()->getCurrentState().hasAttachedBody(from_object_token))
        return true;

      char msg[100];
      snprintf(msg, sizeof(msg), "'%s' object must be either a robot link or an attached collision object",
               from_object.c_str());

      comment = msg;
      return false;
    });

    container.insert(std::move(applicability_filter));
  }

  /**
   * Move To Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("approach", solver);
    stage->properties().set("marker_ns", "approach_object");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(approach_min_distance, approach_max_distance);

    stage->setIKFrame(from_object);

    // Set hand forward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = to_object;
    vec.vector.x = 1.0;
    stage->setDirection(vec);

    auto approach_stage = stage.get();

    container.insert(std::move(stage));

    // Execute callback
    if (approach_stage_cb)
      approach_stage_cb(*approach_stage);
  }

  /**
   * Generate Pre-Approach Poses
   */
  {
    // Sample insertion pose
    auto stage = std::make_unique<moveit::task_constructor::stages::GenerateInsertionPose>("generate insertion pose");
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);
    stage->properties().set("marker_ns", "grasp_pose");

    stage->setObject(to_object);
    stage->setObjectOffset(object_offset);
    stage->setAngleDelta(angle_delta);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);

    wrapper->setIKFrame(from_object);

    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "eef", "group" });
    wrapper->properties().configureInitFrom(moveit::task_constructor::Stage::INTERFACE, { "target_pose" });

    container.insert(std::move(wrapper));
  }
}

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::Stage* monitoring_stage_ptr,          //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& object_offset,                         //
              double angle_delta,                                             //
              double pre_approach_min_distance,                               //
              double pre_approach_max_distance,                               //
              double approach_distance,                                       //
              const StageCallback& pre_approach_stage_cb,                     //
              const StageCallback& approach_stage_cb)                         //
{
  if (approach_distance == 0.0)
    ROS_WARN("Use the approach() method without the 'pre_approach_distance'");

  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

  // Compute pre-approach frame
  Eigen::Isometry3d pre_approach = object_offset;
  pre_approach.translate(Eigen::Vector3d(-approach_distance, 0, 0));

  /**
   * Move To Pre-Approach
   */
  {
    /// change stage name
    auto stage_cb = [&pre_approach_stage_cb](moveit::task_constructor::Stage& stage) {
      stage.setName("move to pre-approach");

      if (pre_approach_stage_cb)
        pre_approach_stage_cb(stage);
    };

    approach(container,                  //
             monitoring_stage_ptr,       //
             solver,                     //
             stage_name,                 //
             group_name,                 //
             eef_name,                   //
             from_object,                //
             to_object,                  //
             pre_approach,               // use pre-approach frame instead of object
             angle_delta,                //
             pre_approach_min_distance,  //
             pre_approach_max_distance,  //
             stage_cb);                  //
  }

  /**
   * Move To Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("move to approach", solver);
    stage->setGroup(group_name);

    stage->setIKFrame(from_object);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object;
    direction.vector.x = approach_distance;
    stage->setDirection(direction);

    auto approach_stage = stage.get();

    container.insert(std::move(stage));

    // Execute callback
    if (approach_stage_cb)
      approach_stage_cb(*approach_stage);
  }
}

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             const StageCallback& retreat_stage_cb)                          //
{
  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(retreat_min_distance, retreat_max_distance);
    stage->setIKFrame(ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -1.0;
    stage->setDirection(vec);

    auto retreat_stage = stage.get();

    container.insert(std::move(stage));

    if (retreat_stage_cb)
      retreat_stage_cb(*retreat_stage);
  }
}

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double pre_retreat_distance,                                    //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             const StageCallback& pre_retreat_stage_cb,                      //
             const StageCallback& retreat_stage_cb)                          //
{
  /**
   * Pre-Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("pre-lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setIKFrame(ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -pre_retreat_distance;
    stage->setDirection(vec);

    auto pre_retreat_stage = stage.get();

    container.insert(std::move(stage));

    if (pre_retreat_stage_cb)
      pre_retreat_stage_cb(*pre_retreat_stage);
  }

  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(retreat_min_distance, retreat_max_distance);
    stage->setIKFrame(ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -1.0;
    stage->setDirection(vec);

    auto retreat_stage = stage.get();

    container.insert(std::move(stage));

    if (retreat_stage_cb)
      retreat_stage_cb(*retreat_stage);
  }
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                //
                     moveit::task_constructor::Stage* monitoring_stage_ptr,             //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,     //
                     const std::string& stage_name,                                     //
                     const std::string& group_name,                                     //
                     const std::string& eef_name,                                       //
                     const std::string& from_object,                                    //
                     const std::string& to_object,                                      //
                     const Eigen::Isometry3d& object_offset,                            //
                     double angle_delta,                                                //
                     double pre_approach_min_distance,                                  //
                     double pre_approach_max_distance,                                  //
                     double approach_distance,                                          //
                     double pre_retreat_distance,                                       //
                     double retreat_min_distance,                                       //
                     double retreat_max_distance,                                       //
                     moveit::task_constructor::Stage::pointer&& pre_retreat_stage_ptr,  //
                     const StageCallback& pre_approach_stage_cb,                        //
                     const StageCallback& approach_stage_cb,                            //
                     const StageCallback& pre_retreat_stage_cb,                         //
                     const StageCallback& retreat_stage_cb)                             //
{
  /**
   * Approach
   */
  {
    mtc::approach(container,                  //
                  monitoring_stage_ptr,       //
                  solver,                     //
                  stage_name,                 //
                  group_name,                 //
                  eef_name,                   //
                  from_object,                //
                  to_object,                  //
                  object_offset,              //
                  angle_delta,                //
                  pre_approach_min_distance,  //
                  pre_approach_max_distance,  //
                  approach_distance,          //
                  pre_approach_stage_cb,      //
                  approach_stage_cb);         //
  }

  /**
   * Pre-Retreat
   */
  {
    container.insert(std::move(pre_retreat_stage_ptr));
  }

  /**
   * Retreat
   */
  {
    mtc::retreat(container,             //
                 solver,                //
                 to_object,             //
                 from_object,           //
                 retreat_min_distance,  //
                 retreat_max_distance,  //
                 retreat_stage_cb);     //
  }
}

}  // namespace mtc
