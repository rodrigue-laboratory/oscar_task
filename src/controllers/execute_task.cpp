#include <mimik_task_space/controllers/execute_task.h>

#include <mimik_task_space/mtc/property_helper.h>
#include <moveit/planning_scene/planning_scene.h>

namespace controllers {

ExecuteTaskManager::ExecuteTaskManager(){};

void ExecuteTaskManager::addCallback(const std::string& name, FillExecuteTaskCallback& callback)
{
  auto pair = fill_cb_map_.insert_or_assign(name, callback);

  if (!pair.second)
    ROS_WARN("Previous callback was overwritten");
}

bool ExecuteTaskManager::generateCallbacks(moveit::task_constructor::Task& task)
{
  if (task.solutions().empty())
  {
    ROS_WARN_STREAM("Empty solutions for task: " << task.name());
    return false;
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

  planning_scene::PlanningScene start_scene(task.getRobotModel());
  start_scene.setPlanningSceneMsg(solution_msg.start_scene);

  for (const auto& sub_trajectory : solution_msg.sub_trajectory)
  {
    const std::string controller_name_property = "controller_name";
    uint32_t id = sub_trajectory.info.id;
    uint32_t stage_id = sub_trajectory.info.stage_id;

    std::cout << "==========" << std::endl;
    std::cout << "id: " << id << std::endl;
    std::cout << "stage_id: " << stage_id << std::endl;

    const moveit::task_constructor::Stage* stage = task.stages(stage_id - 1);

    if (!stage)
      continue;

    std::string stage_name = stage->name();
    std::cout << "stage_name: " << stage_name << std::endl;

    std::string controller_name;
    if (!mtc::getPropertyValue<std::string>(*stage, controller_name_property, controller_name))
    {
      continue;
    }

    std::cout << "controller_id: " << controller_name << std::endl;

    // Create full scene for this subtrajectory
    start_scene.setPlanningSceneDiffMsg(sub_trajectory.scene_diff);

    moveit_msgs::PlanningScene scene_msg;
    start_scene.getPlanningSceneMsg(scene_msg);

    start_scene.clearDiffs();  // remove diff, sub_trajectory is wrt. the start state

    // fill out execution callback
    auto it = fill_cb_map_.find(controller_name);
    if (it == fill_cb_map_.end())
    {
      ROS_ERROR_STREAM("Cannot find " << controller_name << ". Did you forget to add the callback?");
      return false;
    }

    auto execute_cb = it->second(solution_msg.task_id, stage, controller_name, scene_msg, sub_trajectory);

    if (!execute_cb)
    {
      ROS_ERROR_STREAM("FillCallback returned error. Clearing execute vector.");
      execute_cb_vec_.clear();
      return false;
    }

    execute_cb_vec_.push_back(execute_cb);
  }
  return true;
}

const std::vector<ExecuteTaskCallback>& ExecuteTaskManager::getExecuteCallbacks()
{
  return execute_cb_vec_;
}

}  // namespace controllers
