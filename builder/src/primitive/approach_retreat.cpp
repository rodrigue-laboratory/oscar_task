
#include <oscar/task_builder/primitive/approach_retreat.h>
#include <oscar/task_builder/predicates.h>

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

namespace oscar {
namespace task_builder {

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::Stage* monitoring_stage_ptr,          //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double angle_delta,                                             //
              double approach_min_distance,                                   //
              double approach_max_distance,                                   //
              StageWrapper::pointer&& approach_wrapper)                       //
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
    applicability_filter->setPredicate(predicate::objectIsAttachedToRobot(from_object));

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

    stage->setIKFrame(from_object_offset, from_object);

    // Set hand forward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = to_object;
    vec.vector.x = 1.0;
    stage->setDirection(vec);
    stage->setDirectionOffset(to_object_offset);

    // Execute callback
    if (approach_wrapper)
      approach_wrapper->wrapStage(container, std::move(stage));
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
    stage->setObjectOffset(to_object_offset);
    stage->setAngleDelta(angle_delta);
    stage->setMonitoredStage(monitoring_stage_ptr);  // hook into successful initial-phase solutions
    stage->setRotationAxis(Eigen::Vector3d::UnitX());

    // Compute IK
    auto wrapper = std::make_unique<moveit::task_constructor::stages::ComputeIK>("pose IK", std::move(stage));
    wrapper->setMaxIKSolutions(1);
    wrapper->setMinSolutionDistance(1.0);

    wrapper->setIKFrame(from_object_offset, from_object);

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
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double angle_delta,                                             //
              double pre_approach_min_distance,                               //
              double pre_approach_max_distance,                               //
              double approach_distance,                                       //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper)                       //
{
  if (approach_distance == 0.0)
    ROS_WARN("Use the approach() method without the 'pre_approach_distance'");

  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

  // Compute pre-approach frame
  Eigen::Isometry3d pre_approach = to_object_offset;
  pre_approach.translate(Eigen::Vector3d(-approach_distance, 0, 0));

  /**
   * Move To Pre-Approach
   */
  {
    /// change stage name
    if (pre_approach_wrapper)
      pre_approach_wrapper->insertCallback(
          [](moveit::task_constructor::Stage& stage) { stage.setName("move to pre-approach"); });

    approach(container,                         //
             monitoring_stage_ptr,              //
             solver,                            //
             stage_name,                        //
             group_name,                        //
             eef_name,                          //
             from_object,                       //
             from_object_offset,                //
             to_object,                         //
             pre_approach,                      // use pre-approach frame instead of object
             angle_delta,                       //
             pre_approach_min_distance,         //
             pre_approach_max_distance,         //
             std::move(pre_approach_wrapper));  //
  }

  /**
   * Move To Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("move to approach", solver);
    stage->setGroup(group_name);

    stage->setIKFrame(from_object_offset, from_object);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object;
    direction.vector.x = approach_distance;
    stage->setDirection(direction);
    stage->setDirectionOffset(to_object_offset);

    // Execute callback
    if (approach_wrapper)
      approach_wrapper->wrapStage(container, std::move(stage));
  }
}

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const Eigen::Isometry3d& ik_frame_offset,                       //
             const std::string& from_object,                                 //
             const Eigen::Isometry3d& from_object_offset,                    //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             StageWrapper::pointer&& retreat_wrapper)                        //
{
  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(retreat_min_distance, retreat_max_distance);
    stage->setIKFrame(ik_frame_offset, ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -1.0;
    stage->setDirection(vec);
    stage->setDirectionOffset(from_object_offset);

    if (retreat_wrapper)
      retreat_wrapper->wrapStage(container, std::move(stage));
  }
}

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const Eigen::Isometry3d& ik_frame_offset,                       //
             const std::string& from_object,                                 //
             const Eigen::Isometry3d& from_object_offset,                    //
             double pre_retreat_distance,                                    //
             double retreat_min_distance,                                    //
             double retreat_max_distance,                                    //
             StageWrapper::pointer&& pre_retreat_wrapper,                    //
             StageWrapper::pointer&& retreat_wrapper)                        //
{
  /**
   * Pre-Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("pre-lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setIKFrame(ik_frame_offset, ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -pre_retreat_distance;
    stage->setDirection(vec);
    stage->setDirectionOffset(from_object_offset);

    if (pre_retreat_wrapper)
      pre_retreat_wrapper->wrapStage(container, std::move(stage));
  }

  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setMinMaxDistance(retreat_min_distance, retreat_max_distance);
    stage->setIKFrame(ik_frame_offset, ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -1.0;
    stage->setDirection(vec);
    stage->setDirectionOffset(from_object_offset);

    if (retreat_wrapper)
      retreat_wrapper->wrapStage(container, std::move(stage));
  }
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::Stage* monitoring_stage_ptr,               //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double angle_delta,                                                  //
                     double pre_approach_min_distance,                                    //
                     double pre_approach_max_distance,                                    //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_min_distance,                                         //
                     double retreat_max_distance,                                         //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper)                             //
{
  /**
   * Approach
   */
  {
    approach(container,             //
             monitoring_stage_ptr,  //
             solver,                //
             stage_name,            //
             group_name,            //
             eef_name,              //
             from_object,           //
             from_object_offset,
             to_object,                        //
             to_object_offset,                 //
             angle_delta,                      //
             pre_approach_min_distance,        //
             pre_approach_max_distance,        //
             approach_distance,                //
             std::move(pre_approach_wrapper),  //
             std::move(approach_wrapper));     //
  }

  /**
   * Post-Approach
   */
  {
    container.insert(std::move(post_approach_stage_ptr));
  }

  /**
   * Retreat
   */
  {
    retreat(container,           //
            solver,              //
            from_object,         //
            from_object_offset,  //
            to_object,           //
            to_object_offset,    //
            pre_retreat_distance,
            retreat_min_distance,            //
            retreat_max_distance,            //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }
}

}  // namespace task_builder
}  // namespace oscar
