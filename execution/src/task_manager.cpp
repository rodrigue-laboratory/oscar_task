#include <mimik/task_execution/task_manager.h>

#include <mimik/task_builder/property_names.h>
#include <mimik/task_builder/property_helper.h>

#include <moveit/planning_scene/planning_scene.h>

#include <std_msgs/Duration.h>

namespace mimik {
namespace task_execution {

TaskManager::TaskManager()
{
  ros::NodeHandle nh;

  controller_manager_ = std::make_shared<ControllerManager>(nh);

  if (controller_manager_->init())
    initialized_ = true;
};

void TaskManager::addController(const std::string& id, ControllerBasePtr controller)
{
  auto pair = controller_map_.insert_or_assign(id, controller);

  if (!pair.second)
    ROS_WARN("Previous callback was overwritten");
}

std::vector<ControllerCallbackPair> TaskManager::generateCallbacks(moveit::task_constructor::Task& task,
                                                                   planning_scene::PlanningScenePtr start_scene,
                                                                   bool skip_1st_diff)
{
  std::vector<ControllerCallbackPair> controller_callbacks;

  if (task.solutions().empty())
  {
    ROS_WARN_STREAM("Empty solutions for task: " << task.name());
    return controller_callbacks;
  }

  // introspection needed to populate message
  moveit_task_constructor_msgs::Solution solution_msg;
  task.solutions().front()->toMsg(solution_msg, &task.introspection());

  std::cout << "Sub Solutions" << std::endl;
  std::cout << "-------------" << std::endl;

  std::cout << "task_id = " << solution_msg.task_id << std::endl;

  for (const auto& sub_solution : solution_msg.sub_solution)
  {
    std::cout << "id = " << sub_solution.info.id << std::endl;
    std::cout << "stage_id = " << sub_solution.info.stage_id << std::endl;
  }
  std::cout << "-------------" << std::endl;

  if (!start_scene)
  {
    start_scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
    start_scene->setPlanningSceneMsg(solution_msg.start_scene);
  }

  std::vector<moveit_task_constructor_msgs::SubTrajectory> regroup_subtrajectories;
  const std::string MTC_EXECUTE_STAGE_ID = "joint_position_controller";

  for (std::size_t i = 0; i < solution_msg.sub_trajectory.size(); ++i)
  {
    auto& sub_trajectory = solution_msg.sub_trajectory[i];

    uint32_t id = sub_trajectory.info.id;
    uint32_t stage_id = sub_trajectory.info.stage_id;

    std::cout << "==========" << std::endl;
    std::cout << "id: " << id << std::endl;
    std::cout << "stage_id: " << stage_id << std::endl;

    const moveit::task_constructor::Stage* stage = task.stages(stage_id - 1);

    if (!stage)
      continue;

    // Create full scene for this subtrajectory
    if (id != 1 || !skip_1st_diff)
      start_scene->setPlanningSceneDiffMsg(sub_trajectory.scene_diff);

    std::string stage_name = stage->name();
    std::cout << "stage_name: " << stage_name << std::endl;

    std::string controller_id;
    if (!task_builder::getPropertyValue<std::string>(*stage, task_builder::property_name::CONTROLLER_ID, controller_id))
    {
      continue;
    }

    std::cout << "controller_id: " << controller_id << std::endl;
    // fill out execution callback
    auto it = controller_map_.find(controller_id);
    if (it == controller_map_.end())
    {
      ROS_ERROR_STREAM("Cannot find " << controller_id << ". Did you forget to add the subtask?");
      controller_callbacks.clear();
      return controller_callbacks;
    }

    // HACK regroup MTC execute task solutions in one call
    if (i + 1 < solution_msg.sub_trajectory.size())
    {
      std::string next_controller_id;
      auto next_stage_id = solution_msg.sub_trajectory[i + 1].info.stage_id;

      const moveit::task_constructor::Stage* next_stage = task.stages(next_stage_id - 1);
      if (next_stage)
        task_builder::getPropertyValue<std::string>(*next_stage, task_builder::property_name::CONTROLLER_ID,
                                                    next_controller_id);

      if (controller_id == MTC_EXECUTE_STAGE_ID && controller_id == next_controller_id)
      {
        if (regroup_subtrajectories.empty())
          regroup_subtrajectories.push_back(sub_trajectory);

        regroup_subtrajectories.emplace_back(solution_msg.sub_trajectory[i + 1]);
        continue;
      }
    }
    if (!regroup_subtrajectories.empty())
    {
      sub_trajectory = regroup_subtrajectories[0];
      auto previous_end_time = regroup_subtrajectories[0].trajectory.joint_trajectory.points.back().time_from_start;

      for (std::size_t j = 1; j < regroup_subtrajectories.size(); ++j)
      {
        auto current_time = previous_end_time;
        auto& add_subtrajectory = regroup_subtrajectories[j];

        if (add_subtrajectory.trajectory.joint_trajectory.points.size() <= 1)
          continue;

        for (std::size_t k = 1; k < add_subtrajectory.trajectory.joint_trajectory.points.size(); ++k)
        {
          auto& point = add_subtrajectory.trajectory.joint_trajectory.points[k];

          current_time = previous_end_time + point.time_from_start;
          point.time_from_start = current_time;

          sub_trajectory.trajectory.joint_trajectory.points.push_back(point);
        }

        previous_end_time = current_time;
      }
      regroup_subtrajectories.clear();
    }

    SubTaskSolution sub_solution;
    sub_solution.task_id = solution_msg.task_id;
    sub_solution.stage_ptr = stage;
    sub_solution.sub_trajectory_msg = sub_trajectory;

    sub_solution.scene = planning_scene::PlanningScene::clone(start_scene);

    auto controller_callback = it->second->generateCallback(sub_solution);

    if (!controller_callback)
    {
      ROS_ERROR_STREAM("FillCallback returned error. Clearing execute vector.");
      controller_callbacks.clear();
      return controller_callbacks;
    }

    controller_callbacks.push_back(std::make_pair(stage_name, controller_callback));
  }
  return controller_callbacks;
}

bool TaskManager::execute(const std::vector<ControllerCallbackPair>& callbacks)
{
  if (!initialized_)
  {
    ROS_ERROR("Execute task manager is not initialized, cannot execute callbacks.");
    return false;
  }

  for (const auto& callback : callbacks)
  {
    std::cout << "==================" << std::endl;
    std::cout << "Stage: " << callback.first << std::endl;
    std::cout << "Execute controller "
              << " (PRESS ENTER)" << std::endl;

    // moveit_benchmark_suite::waitForKeyPress();

    if (!callback.second(*controller_manager_))
      return false;
  }

  return true;
}

}  // namespace task_execution
}  // namespace mimik
