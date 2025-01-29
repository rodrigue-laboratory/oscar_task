#pragma once

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/task.h>
#include <moveit/macros/class_forward.h>

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {

/**
 * @brief Creates execution callbacks from an MTC task, based on callbacks added at runtime
 */
MOVEIT_CLASS_FORWARD(TaskManager);
class TaskManager
{
public:
  using PoolID = std::size_t;

  TaskManager(std::size_t pool_size);

  /// controller's used by all pools
  void addController(const std::string& id, ControllerBasePtr controller);

  void setInitialPlanningScene(planning_scene::PlanningSceneConstPtr planning_scene, PoolID id);
  void setInitialPlanningScene(const moveit_msgs::PlanningScene& planning_scene,
                               const moveit::core::RobotModelConstPtr& robot_model, PoolID id);

  void addSolution(const moveit_task_constructor_msgs::Solution& solution, PoolID id);
  void addSubTrajectory(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory, PoolID id);

  bool executeSolution(PoolID id, planning_scene::PlanningSceneConstPtr& end_scene,
                       const std::string& merge_controller_id = "", bool pause = false);

private:
  struct ExecuteParams
  {
    // const moveit_task_constructor_msgs::SubTrajectory* sub_trajectory;
    planning_scene::PlanningSceneConstPtr planning_scene;
    ControllerBasePtr controller;
    std::string controller_id;
    std::any controller_any_params;
  };

  bool isSceneQueueEmpty(PoolID id);
  bool isSceneMsgQueueEmpty(PoolID id);
  bool isSubTrajectoryQueueEmpty(PoolID id);
  bool isExecuteParamsQueueEmpty(PoolID id);

  void stopExecution(PoolID id);

  std::deque<std::atomic_bool> run_controller_workers_;
  std::deque<std::atomic_bool> run_scene_workers_;
  std::deque<std::atomic_bool> run_trajectory_merger_workers_;

  std::vector<std::queue<planning_scene::PlanningSceneConstPtr>> scene_queues_;
  std::vector<std::queue<const moveit_msgs::PlanningScene*>> scene_msg_queues_;
  std::vector<std::queue<const moveit_task_constructor_msgs::SubTrajectory*>> sub_trajectory_queues_;
  std::vector<std::queue<std::shared_ptr<ExecuteParams>>> execute_params_queues_;

  std::deque<std::mutex> mutex_scene_queues_;
  std::deque<std::mutex> mutex_scene_msg_queues_;
  std::deque<std::mutex> mutex_sub_trajectory_queues_;
  std::deque<std::mutex> mutex_execute_params_queues_;

  bool initialized_ = false;

  std::map<std::string, ControllerBasePtr> controller_map_;

  std::shared_ptr<ControllerManager> controller_manager_;

  std::vector<planning_scene::PlanningSceneConstPtr> initial_scenes_;

  const std::size_t MAX_POOL_SIZE;
};

}  // namespace task_execution
}  // namespace mimik
