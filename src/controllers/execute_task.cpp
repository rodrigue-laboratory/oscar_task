#include <mimik_task_space/controllers/execute_task.h>
#include <mimik_task_space/mtc/property_names.h>

#include <mimik_task_space/mtc/property_helper.h>
#include <moveit/planning_scene/planning_scene.h>

// Moveit Benchmark Suite
#include <moveit_benchmark_suite/utils.h>

namespace controllers {

ExecuteTaskManager::ExecuteTaskManager()
{
  ros::NodeHandle nh;

  controller_manager_ = std::make_shared<ControllerManager>(nh);

  if (controller_manager_->init())
    initialized_ = true;
};

void ExecuteTaskManager::addController(const std::string& id, ControllerBase& controller_base)
{
  auto pair = controller_map_.insert_or_assign(id, controller_base);

  if (!pair.second)
    ROS_WARN("Previous callback was overwritten");
}

std::vector<std::pair<std::string, ExecuteTaskCallback>>
ExecuteTaskManager::generateCallbacks(moveit::task_constructor::Task& task)
{
  std::vector<std::pair<std::string, ExecuteTaskCallback>> execute_cb_vec;

  if (task.solutions().empty())
  {
    ROS_WARN_STREAM("Empty solutions for task: " << task.name());
    return execute_cb_vec;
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

  auto start_scene = std::make_shared<planning_scene::PlanningScene>(task.getRobotModel());
  start_scene->setPlanningSceneMsg(solution_msg.start_scene);

  for (const auto& sub_trajectory : solution_msg.sub_trajectory)
  {
    uint32_t id = sub_trajectory.info.id;
    uint32_t stage_id = sub_trajectory.info.stage_id;

    std::cout << "==========" << std::endl;
    std::cout << "id: " << id << std::endl;
    std::cout << "stage_id: " << stage_id << std::endl;

    const moveit::task_constructor::Stage* stage = task.stages(stage_id - 1);

    if (!stage)
      continue;

    // Create full scene for this subtrajectory
    start_scene->setPlanningSceneDiffMsg(sub_trajectory.scene_diff);

    std::string stage_name = stage->name();
    std::cout << "stage_name: " << stage_name << std::endl;

    std::string controller_id;
    if (!mtc::getPropertyValue<std::string>(*stage, mtc::property_name::CONTROLLER_ID_NAME, controller_id))
    {
      continue;
    }

    std::cout << "controller_id: " << controller_id << std::endl;

    SubTaskSolution sub_solution;
    sub_solution.task_id = solution_msg.task_id;
    sub_solution.stage_ptr = stage;
    sub_solution.sub_trajectory_msg = sub_trajectory;

    sub_solution.scene = planning_scene::PlanningScene::clone(start_scene);

    // fill out execution callback
    auto it = controller_map_.find(controller_id);
    if (it == controller_map_.end())
    {
      ROS_ERROR_STREAM("Cannot find " << controller_id << ". Did you forget to add the controller?");
      return execute_cb_vec;
    }

    auto execute_cb = it->second.generateCallback(sub_solution);

    if (!execute_cb)
    {
      ROS_ERROR_STREAM("FillCallback returned error. Clearing execute vector.");
      execute_cb_vec.clear();
      return execute_cb_vec;
    }

    execute_cb_vec.push_back(std::make_pair(stage_name, execute_cb));
  }
  return execute_cb_vec;
}

bool ExecuteTaskManager::execute(const std::vector<std::pair<std::string, ExecuteTaskCallback>>& callbacks)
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

    moveit_benchmark_suite::waitForKeyPress();

    if (!callback.second(*controller_manager_))
      return false;
  }

  return true;
}

}  // namespace controllers
