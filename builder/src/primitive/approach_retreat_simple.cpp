
#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/predicates.h>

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

#include <eigen_conversions/eigen_msg.h>

using namespace moveit::task_constructor;

namespace mimik {
namespace task_builder {

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper)
{
  approach(container,    //
           solver,       //
           stage_name,   //
           group_name,   //
           eef_name,     //
           from_object,  //
           Eigen::Isometry3d::Identity(),
           to_object,  //
           Eigen::Isometry3d::Identity(),
           pre_approach_distance,            //
           approach_distance,                //
           std::move(move_to_wrapper),       //
           std::move(pre_approach_wrapper),  //
           std::move(approach_wrapper));     //
}

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper)                       //

{
  approach(container,    //
           solver,       //
           stage_name,   //
           group_name,   //
           eef_name,     //
           from_object,  //
           from_object_offset,
           to_object,  //
           Eigen::Isometry3d::Identity(),
           pre_approach_distance,            //
           approach_distance,                //
           std::move(move_to_wrapper),       //
           std::move(pre_approach_wrapper),  //
           std::move(approach_wrapper));     //
}

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper)                       //
{
  approach(container,    //
           solver,       //
           stage_name,   //
           group_name,   //
           eef_name,     //
           from_object,  //
           Eigen::Isometry3d::Identity(),
           to_object,                        //
           to_object_offset,                 //
           pre_approach_distance,            //
           approach_distance,                //
           std::move(move_to_wrapper),       //
           std::move(pre_approach_wrapper),  //
           std::move(approach_wrapper));     //
}

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double pre_approach_distance,                                   //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& pre_approach_wrapper,                   //
              StageWrapper::pointer&& approach_wrapper)                       //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

  /**
   * Move To Pre-Approach Start
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to init", solver);
    stage->setGroup(group_name);
    stage->setIKFrame(from_object_offset, from_object);

    // Set Goal as the start of the pre retreat + approach distance
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = to_object;

    auto tf = to_object_offset;
    tf.translate(Eigen::Vector3d(-(pre_approach_distance + approach_distance), 0, 0));

    tf::poseEigenToMsg(tf, goal.pose);
    stage->setGoal(goal);

    if (move_to_wrapper)
      move_to_wrapper->wrapStage(container, std::move(stage));
  }

  /**
   * Move Relative Pre-Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("move rel pre-approach", solver);
    stage->setGroup(group_name);

    stage->setIKFrame(from_object_offset, from_object);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object;
    direction.vector.x = pre_approach_distance;
    stage->setDirection(direction);
    stage->setDirectionOffset(to_object_offset);

    // Execute callback
    if (pre_approach_wrapper)
      pre_approach_wrapper->wrapStage(container, std::move(stage));
  }

  /**
   * Move Relative Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("move rel approach", solver);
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

void approach(moveit::task_constructor::ContainerBase& container,             //
              moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
              const std::string& stage_name,                                  //
              const std::string& group_name,                                  //
              const std::string& eef_name,                                    //
              const std::string& from_object,                                 //
              const Eigen::Isometry3d& from_object_offset,                    //
              const std::string& to_object,                                   //
              const Eigen::Isometry3d& to_object_offset,                      //
              double approach_distance,                                       //
              StageWrapper::pointer&& move_to_wrapper,                        //
              StageWrapper::pointer&& approach_wrapper)                       //
{
  /**
   * Move To Begining
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveTo>("move to", solver);
    stage->setGroup(group_name);
    stage->setIKFrame(from_object_offset, from_object);

    // Set Goal as the start of the pre retreat + approach distance
    geometry_msgs::PoseStamped goal;
    goal.header.frame_id = to_object;

    auto tf = to_object_offset;
    tf.translate(Eigen::Vector3d(-approach_distance, 0, 0));

    tf::poseEigenToMsg(tf, goal.pose);
    stage->setGoal(goal);

    if (move_to_wrapper)
      move_to_wrapper->wrapStage(container, std::move(stage));
  }

  /**
   * Move Relative Approach
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("move rel approach", solver);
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
             double pre_retreat_distance,                                    //
             double retreat_distance,                                        //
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
    stage->setIKFrame(ik_frame_offset, ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -retreat_distance;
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
             double retreat_distance,                                        //
             StageWrapper::pointer&& retreat_wrapper)                        //
{
  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setIKFrame(ik_frame_offset, ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -retreat_distance;
    stage->setDirection(vec);
    stage->setDirectionOffset(from_object_offset);

    if (retreat_wrapper)
      retreat_wrapper->wrapStage(container, std::move(stage));
  }
}

void retreat(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             const std::string& ik_frame,                                    //
             const std::string& from_object,                                 //
             double pre_retreat_distance,                                    //
             double retreat_distance,                                        //
             StageWrapper::pointer&& pre_retreat_wrapper,                    //
             StageWrapper::pointer&& retreat_wrapper)                        //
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

    if (pre_retreat_wrapper)
      pre_retreat_wrapper->wrapStage(container, std::move(stage));
  }

  /**
   * Lift Up
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("lift up", solver);
    stage->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT, { "group" });
    stage->setIKFrame(ik_frame);
    stage->properties().set("marker_ns", "lift_object");

    // Set upward direction
    geometry_msgs::Vector3Stamped vec;
    vec.header.frame_id = from_object;
    vec.vector.x = -retreat_distance;
    stage->setDirection(vec);

    if (retreat_wrapper)
      retreat_wrapper->wrapStage(container, std::move(stage));
  }
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const std::string& to_object,                                        //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper)
{
  approachRetreat(container,                           //
                  solver,                              //
                  stage_name,                          //
                  group_name,                          //
                  eef_name,                            //
                  from_object,                         //
                  Eigen::Isometry3d::Identity(),       //
                  to_object,                           //
                  Eigen::Isometry3d::Identity(),       //
                  pre_approach_distance,               //
                  approach_distance,                   //
                  pre_retreat_distance,                //
                  retreat_distance,                    //
                  std::move(post_approach_stage_ptr),  //
                  std::move(move_to_wrapper),          //
                  std::move(pre_approach_wrapper),     //
                  std::move(approach_wrapper),         //
                  std::move(pre_retreat_wrapper),      //
                  std::move(retreat_wrapper));         //
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper)
{
  approachRetreat(container,                           //
                  solver,                              //
                  stage_name,                          //
                  group_name,                          //
                  eef_name,                            //
                  from_object,                         //
                  from_object_offset,                  //
                  to_object,                           //
                  Eigen::Isometry3d::Identity(),       //
                  pre_approach_distance,               //
                  approach_distance,                   //
                  pre_retreat_distance,                //
                  retreat_distance,                    //
                  std::move(post_approach_stage_ptr),  //
                  std::move(move_to_wrapper),          //
                  std::move(pre_approach_wrapper),     //
                  std::move(approach_wrapper),         //
                  std::move(pre_retreat_wrapper),      //
                  std::move(retreat_wrapper));         //
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper)
{
  approachRetreat(container,                           //
                  solver,                              //
                  stage_name,                          //
                  group_name,                          //
                  eef_name,                            //
                  from_object,                         //
                  Eigen::Isometry3d::Identity(),       //
                  to_object,                           //
                  to_object_offset,                    //
                  pre_approach_distance,               //
                  approach_distance,                   //
                  pre_retreat_distance,                //
                  retreat_distance,                    //
                  std::move(post_approach_stage_ptr),  //
                  std::move(move_to_wrapper),          //
                  std::move(pre_approach_wrapper),     //
                  std::move(approach_wrapper),         //
                  std::move(pre_retreat_wrapper),      //
                  std::move(retreat_wrapper));         //
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double pre_approach_distance,                                        //
                     double approach_distance,                                            //
                     double pre_retreat_distance,                                         //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& pre_approach_wrapper,                        //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& pre_retreat_wrapper,                         //
                     StageWrapper::pointer&& retreat_wrapper)                             //
{
  /**
   * Approach
   */
  {
    approach(container,                        //
             solver,                           //
             stage_name,                       //
             group_name,                       //
             eef_name,                         //
             from_object,                      //
             from_object_offset,               //
             to_object,                        //
             to_object_offset,                 //
             pre_approach_distance,            //
             approach_distance,                //
             std::move(move_to_wrapper),       //
             std::move(pre_approach_wrapper),  //
             std::move(approach_wrapper));     //
  }

  /**
   * Post-Approach
   */
  {
    if (post_approach_stage_ptr)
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
            retreat_distance,                //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }
}

void approachRetreat(moveit::task_constructor::ContainerBase& container,                  //
                     moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                     const std::string& stage_name,                                       //
                     const std::string& group_name,                                       //
                     const std::string& eef_name,                                         //
                     const std::string& from_object,                                      //
                     const Eigen::Isometry3d& from_object_offset,                         //
                     const std::string& to_object,                                        //
                     const Eigen::Isometry3d& to_object_offset,                           //
                     double approach_distance,                                            //
                     double retreat_distance,                                             //
                     moveit::task_constructor::Stage::pointer&& post_approach_stage_ptr,  //
                     StageWrapper::pointer&& move_to_wrapper,                             //
                     StageWrapper::pointer&& approach_wrapper,                            //
                     StageWrapper::pointer&& retreat_wrapper)                             //
{
  /**
   * Approach
   */
  {
    approach(container,                     //
             solver,                        //
             stage_name,                    //
             group_name,                    //
             eef_name,                      //
             from_object,                   //
             from_object_offset,            //
             to_object,                     //
             to_object_offset,              //
             approach_distance,             //
             std::move(move_to_wrapper),    //
             std::move(approach_wrapper));  //
  }

  /**
   * Post-Approach
   */
  {
    if (post_approach_stage_ptr)
      container.insert(std::move(post_approach_stage_ptr));
  }

  /**
   * Retreat
   */
  {
    retreat(container,                    //
            solver,                       //
            from_object,                  //
            from_object_offset,           //
            to_object,                    //
            to_object_offset,             //
            retreat_distance,             //
            std::move(retreat_wrapper));  //
  }
}

}  // namespace task_builder
}  // namespace mimik
