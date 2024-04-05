
#include <mimik_task_space/mtc/grasp_object.h>
#include <mimik_task_space/mtc/approach_retreat.h>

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

namespace mtc {

void graspObject(moveit::task_constructor::ContainerBase& container,             //
                 moveit::task_constructor::Stage* monitoring_stage_ptr,          //
                 moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                 const std::string& stage_name,                                  //
                 const std::string& group_name,                                  //
                 const std::string& eef_name,                                    //
                 const std::string& ik_frame,                                    //
                 const std::string& object,                                      //
                 const Eigen::Isometry3d& object_offset,                         //
                 double angle_delta,                                             //
                 double approach_min_distance,                                   //
                 double approach_max_distance,                                   //
                 double retreat_min_distance,                                    //
                 double retreat_max_distance,                                    //
                 NamePairs& allow_collision_names,                               //
                 NamePairs& attached_object_names,                               //
                 moveit::task_constructor::Stage::pointer&& grasp_object_ptr,    //
                 CallbackGenerator::pointer&& approach_stage_cb,                 //
                 CallbackGenerator::pointer&& retreat_stage_cb)                  //
{
  /**
   * Serial Container
   */
  auto sc = std::make_unique<moveit::task_constructor::SerialContainer>("pick object:");
  sc->setProperty("eef", eef_name);
  sc->setProperty("group", group_name);

  /**
   * Approach Task
   */
  {
    mtc::approach(*sc.get(),                      //
                  monitoring_stage_ptr,           //
                  solver,                         //
                  stage_name,                     //
                  group_name,                     //
                  eef_name,                       //
                  ik_frame,                       //
                  object,                         //
                  object_offset,                  //
                  angle_delta,                    //
                  approach_min_distance,          //
                  approach_max_distance,          //
                  std::move(approach_stage_cb));  //
  }

  /**
   * Allow Collision (hand object)
   */
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (hand,object)");

    for (const auto& pair : allow_collision_names)
      stage->allowCollisions(pair.first, pair.second, true);

    sc->insert(std::move(stage));
  }

  /**
   * Grasp Object
   */
  {
    if (grasp_object_ptr)
      sc->insert(std::move(grasp_object_ptr));
  }

  /**
   * Attach Objects
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");
    for (const auto& pair : attached_object_names)
      stage->attachObject(pair.first, pair.second);

    sc->insert(std::move(stage));
  }

  /**
   * Lift Object
   */
  {
    mtc::retreat(*sc.get(),                     //
                 solver,                        //
                 ik_frame,                      //
                 object,                        //
                 retreat_min_distance,          //
                 retreat_max_distance,          //
                 std::move(retreat_stage_cb));  //
  }

  container.add(std::move(sc));
}

}  // namespace mtc
