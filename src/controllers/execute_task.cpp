#include <mimik_task_space/controllers/execute_task.h>
#include <mimik_task_space/mtc/property_names.h>

#include <mimik_task_space/mtc/property_helper.h>
#include <moveit/planning_scene/planning_scene.h>

// Moveit Benchmark Suite
#include <moveit_benchmark_suite/utils.h>

namespace controllers {

ExecuteTaskManager::ExecuteTaskManager(){};

void ExecuteTaskManager::addController(const std::string& id, ControllerBase& controller_base)
{
  auto pair = controller_map_.insert_or_assign(id, controller_base);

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

    std::string controller_id;
    if (!mtc::getPropertyValue<std::string>(*stage, mtc::property_name::CONTROLLER_ID_NAME, controller_id))
    {
      continue;
    }

    std::cout << "controller_id: " << controller_id << std::endl;

    // Create full scene for this subtrajectory
    start_scene.setPlanningSceneDiffMsg(sub_trajectory.scene_diff);

    start_scene.clearDiffs();  // remove diff, sub_trajectory is wrt. the start state

    SubTaskSolution sub_solution;
    sub_solution.task_id = solution_msg.task_id;
    sub_solution.stage_ptr = stage;
    sub_solution.sub_trajectory_msg = sub_trajectory;
    start_scene.getPlanningSceneMsg(sub_solution.scene_msg);

    // fill out execution callback
    auto it = controller_map_.find(controller_id);
    if (it == controller_map_.end())
    {
      ROS_ERROR_STREAM("Cannot find " << controller_id << ". Did you forget to add the controller?");
      return false;
    }

    auto execute_cb = it->second.generateCallback(sub_solution);

    if (!execute_cb)
    {
      ROS_ERROR_STREAM("FillCallback returned error. Clearing execute vector.");
      execute_cb_vec_.clear();
      return false;
    }

    execute_cb_vec_.push_back(std::make_pair(stage_name, execute_cb));
  }
  return true;
}

const std::vector<std::pair<std::string, ExecuteTaskCallback>>& ExecuteTaskManager::getExecuteCallbacks()
{
  return execute_cb_vec_;
}

bool ExecuteTaskManager::execute(const std::vector<std::pair<std::string, ExecuteTaskCallback>>& callbacks)
{
  ros::NodeHandle nh;

  ControllerManager cm(nh);
  if (!cm.init())
    return false;

  for (const auto& callback : callbacks)
  {
    std::cout << "==================" << std::endl;
    std::cout << "Stage: " << callback.first << std::endl;
    std::cout << "Execute controller "
              << " (PRESS ENTER)" << std::endl;

    moveit_benchmark_suite::waitForKeyPress();

    if (!callback.second(cm))
      return false;
  }

  return true;
}

}  // namespace controllers
