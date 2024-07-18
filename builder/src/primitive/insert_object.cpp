#include <mimik/task_builder/primitive/insert_object.h>
#include <mimik/task_builder/primitive/approach_retreat.h>
#include <mimik/task_builder/primitive/approach_retreat_simple.h>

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

namespace mimik {
namespace task_builder {

void insertAttachObject(moveit::task_constructor::ContainerBase& container,                  //
                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                        const std::string& stage_name,                                       //
                        const moveit::core::JointModelGroup& jmg,                            //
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
                        NamePairs& allow_collision_names,                                    //
                        NamePairs& attached_object_names,                                    //
                        moveit::task_constructor::Stage::pointer&& insert_object_stage_ptr,  //
                        StageWrapper::pointer&& move_to_wrapper,                             //
                        StageWrapper::pointer&& pre_approach_wrapper,                        //
                        StageWrapper::pointer&& approach_wrapper,                            //
                        StageWrapper::pointer&& pre_retreat_wrapper,                         //
                        StageWrapper::pointer&& retreat_wrapper)                             //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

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
    /// Allow Collision (Pre-Insert)
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");
    {
      if (jmg.hasLinkModel(from_object_token))
        stage->allowCollisions(to_object_token, jmg, true);
      else
        stage->allowCollisions(from_object_token, to_object_token, true);
    }

    /// Set stage before approach callback
    if (approach_wrapper)
      approach_wrapper->insertStageBefore(std::move(stage));

    approach(*sc.get(),                        //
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
   * Allow Collision (Pre-Lift)
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-attach)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, true);

    sc->insert(std::move(stage));
  }

  /**
   * Attach Object
   *
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");

    for (const auto& pair : attached_object_names)
      stage->attachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Retreat
   */
  {
    std::string ik_frame;
    // if (release_object && !attached_object_names.empty())
    //   // Object is not attached anymore
    //   ik_frame = attached_object_names.begin()->second;
    // else
    ik_frame = from_object;

    retreat(*sc.get(),                       //
            solver,                          //
            ik_frame,                        //
            from_object_offset,              //
            to_object,                       //
            to_object_offset,                //
            pre_retreat_distance,            //
            retreat_distance,                //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }

  /**
   * Disallow Collision
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (post-lift)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, false);

    sc->insert(std::move(stage));
  }

  container.add(std::move(sc));
}

void insertAttachObject(moveit::task_constructor::ContainerBase& container,                  //
                        moveit::task_constructor::Stage* monitoring_stage_ptr,               //
                        moveit::task_constructor::solvers::PlannerInterfacePtr solver,       //
                        const std::string& stage_name,                                       //
                        const moveit::core::JointModelGroup& jmg,                            //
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
                        NamePairs& allow_collision_names,                                    //
                        NamePairs& attached_object_names,                                    //
                        moveit::task_constructor::Stage::pointer&& insert_object_stage_ptr,  //
                        StageWrapper::pointer&& pre_approach_wrapper,                        //
                        StageWrapper::pointer&& approach_wrapper,                            //
                        StageWrapper::pointer&& pre_retreat_wrapper,                         //
                        StageWrapper::pointer&& retreat_wrapper)                             //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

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
    /// Allow Collision (Pre-Insert)
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");
    {
      if (jmg.hasLinkModel(from_object_token))
        stage->allowCollisions(to_object_token, jmg, true);
      else
        stage->allowCollisions(from_object_token, to_object_token, true);
    }

    /// Set stage before approach callback
    if (approach_wrapper)
      approach_wrapper->insertStageBefore(std::move(stage));

    approach(*sc.get(),                        //
             monitoring_stage_ptr,             //
             solver,                           //
             stage_name,                       //
             group_name,                       //
             eef_name,                         //
             from_object,                      //
             from_object_offset,               //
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
   * Attach Object
   *
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");

    for (const auto& pair : attached_object_names)
      stage->attachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Allow Collision (Pre-Lift)
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-lift)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, true);

    sc->insert(std::move(stage));
  }

  /**
   * Retreat
   */
  {
    std::string ik_frame;
    // if (release_object && !attached_object_names.empty())
    //   // Object is not attached anymore
    //   ik_frame = attached_object_names.begin()->second;
    // else
    ik_frame = from_object;

    retreat(*sc.get(),                       //
            solver,                          //
            ik_frame,                        //
            from_object_offset,              //
            to_object,                       //
            to_object_offset,                //
            pre_retreat_distance,            //
            retreat_min_distance,            //
            retreat_max_distance,            //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }

  /**
   * Disallow Collision
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (post-lift)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, false);

    sc->insert(std::move(stage));
  }

  container.add(std::move(sc));
}

void insertReleaseObject(moveit::task_constructor::ContainerBase& container,                   //
                         moveit::task_constructor::Stage* monitoring_stage_ptr,                //
                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,        //
                         const std::string& stage_name,                                        //
                         const moveit::core::JointModelGroup& jmg,                             //
                         const std::string& group_name,                                        //
                         const std::string& eef_name,                                          //
                         const std::string& from_object,                                       //
                         const Eigen::Isometry3d& from_object_offset,                          //
                         const std::string& to_object,                                         //
                         const Eigen::Isometry3d& to_object_offset,                            //
                         double angle_delta,                                                   //
                         double pre_approach_min_distance,                                     //
                         double pre_approach_max_distance,                                     //
                         double approach_distance,                                             //
                         double pre_retreat_distance,                                          //
                         double retreat_min_distance,                                          //
                         double retreat_max_distance,                                          //
                         NamePairs& diallow_collision_names,                                   //
                         NamePairs& detached_object_names,                                     //
                         moveit::task_constructor::Stage::pointer&& release_object_stage_ptr,  //
                         StageWrapper::pointer&& pre_approach_wrapper,                         //
                         StageWrapper::pointer&& approach_wrapper,                             //
                         StageWrapper::pointer&& pre_retreat_wrapper,                          //
                         StageWrapper::pointer&& retreat_wrapper)                              //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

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
    /// Allow Collision (Pre-Insert)
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");
    {
      if (jmg.hasLinkModel(from_object_token))
        stage->allowCollisions(to_object_token, jmg, true);
      else
        stage->allowCollisions(from_object_token, to_object_token, true);
    }

    /// Set stage before approach callback
    if (approach_wrapper)
      approach_wrapper->insertStageBefore(std::move(stage));

    approach(*sc.get(),                        //
             monitoring_stage_ptr,             //
             solver,                           //
             stage_name,                       //
             group_name,                       //
             eef_name,                         //
             from_object,                      //
             from_object_offset,               //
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
   * Release Object + Detach Object
   */
  {
    /// Release sequence
    sc->insert(std::move(release_object_stage_ptr));

    /// Detach object
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("detach object");

    for (const auto& pair : detached_object_names)
      stage->detachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Retreat
   */
  {
    std::string ik_frame;
    if (!detached_object_names.empty())
      // Object is not attached anymore
      ik_frame = detached_object_names.begin()->second;
    else
      ik_frame = from_object;

    retreat(*sc.get(),                       //
            solver,                          //
            ik_frame,                        //
            from_object_offset,              //
            to_object,                       //
            to_object_offset,                //
            pre_retreat_distance,            //
            retreat_min_distance,            //
            retreat_max_distance,            //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }

  /**
   * Disallow Collision
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (post-lift)");

    if (jmg.hasLinkModel(from_object_token))
      stage->allowCollisions(to_object_token, jmg, false);

    sc->insert(std::move(stage));
  }

  container.add(std::move(sc));
}

void insertReleaseObject(moveit::task_constructor::ContainerBase& container,                   //
                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,        //
                         const std::string& stage_name,                                        //
                         const std::string& group_name,                                        //
                         const std::string& eef_name,                                          //
                         const std::string& ik_frame,                                          //
                         const std::string& from_object,                                       //
                         const Eigen::Isometry3d& from_object_offset,                          //
                         const std::string& to_object,                                         //
                         const Eigen::Isometry3d& to_object_offset,                            //
                         double pre_approach_distance,                                         //
                         double approach_distance,                                             //
                         double pre_retreat_distance,                                          //
                         double retreat_distance,                                              //
                         NamePairs& approach_allow_collision_names,                            //
                         NamePairs& detach_object_names,                                       //
                         NamePairs& retreat_disallow_collision_names,                          //
                         moveit::task_constructor::Stage::pointer&& release_object_stage_ptr,  //
                         StageWrapper::pointer&& move_to,                                      //
                         StageWrapper::pointer&& pre_approach_wrapper,                         //
                         StageWrapper::pointer&& approach_wrapper,                             //
                         StageWrapper::pointer&& pre_retreat_wrapper,                          //
                         StageWrapper::pointer&& retreat_wrapper)                              //
{
  // Remove subframe delimiter, if any
  std::string delimiter = "/";

  std::string from_object_token = from_object.substr(0, from_object.find(delimiter));
  std::string to_object_token = to_object.substr(0, to_object.find(delimiter));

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
    /// Allow Collision (Pre-Insert)
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-insert)");
    {
      for (const auto& pair : approach_allow_collision_names)
        stage->allowCollisions(pair.first, pair.second, true);
    }

    /// Set stage before approach callback
    if (approach_wrapper)
      approach_wrapper->insertStageBefore(std::move(stage));

    approach(*sc.get(),              //
             solver,                 //
             stage_name,             //
             group_name,             //
             eef_name,               //
             from_object,            //
             from_object_offset,     //
             to_object,              //
             to_object_offset,       //
             pre_approach_distance,  //
             approach_distance,      //
             std::move(move_to),
             std::move(pre_approach_wrapper),  //
             std::move(approach_wrapper));     //
  }

  /**
   * Release Object + Detach Object
   */
  {
    /// Release sequence
    sc->insert(std::move(release_object_stage_ptr));

    /// Detach object
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("detach object");

    for (const auto& pair : detach_object_names)
      stage->detachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Retreat
   */
  {
    retreat(*sc.get(),                       //
            solver,                          //
            ik_frame,                        //
            Eigen::Isometry3d::Identity(),   //
            to_object,                       //
            to_object_offset,                //
            pre_retreat_distance,            //
            retreat_distance,                //
            std::move(pre_retreat_wrapper),  //
            std::move(retreat_wrapper));     //
  }

  /**
   * Disallow Collision
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (post-lift)");

    for (const auto& pair : retreat_disallow_collision_names)
      stage->allowCollisions(pair.first, pair.second, false);

    sc->insert(std::move(stage));
  }

  container.add(std::move(sc));
}

}  // namespace task_builder
}  // namespace mimik
