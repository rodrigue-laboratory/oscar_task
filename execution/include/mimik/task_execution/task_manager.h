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
  TaskManager();

  void addController(const std::string& id, ControllerBasePtr controller);

  void setInitialPlanningScene(planning_scene::PlanningScenePtr planning_scene);
  void setInitialPlanningScene(const moveit_msgs::PlanningScene& planning_scene,
                               const moveit::core::RobotModelConstPtr& robot_model);

  void addSolution(const moveit_task_constructor_msgs::Solution& solution);
  void addSubTrajectory(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory);

  bool executeSolution();

private:
  struct ExecuteParams
  {
    const moveit_task_constructor_msgs::SubTrajectory* sub_trajectory;
    planning_scene::PlanningSceneConstPtr planning_scene;
    ControllerBasePtr controller;
  };

  bool isSceneQueueEmpty();
  bool isSceneMsgQueueEmpty();
  bool isSubTrajectoryQueueEmpty();
  bool isExecuteParamsQueueEmpty();

  std::atomic_bool run_controller_worker_{ true };
  std::atomic_bool run_scene_worker_{ true };
  std::atomic_bool run_trajectory_merger_worker_{ true };

  std::queue<planning_scene::PlanningSceneConstPtr> scene_queue_;
  std::queue<const moveit_msgs::PlanningScene*> scene_msg_queue_;
  std::queue<const moveit_task_constructor_msgs::SubTrajectory*> sub_trajectory_queue_;
  std::queue<std::shared_ptr<ExecuteParams>> execute_params_queue_;

  std::mutex mutex_scene_queue_;
  std::mutex mutex_scene_msg_queue_;
  std::mutex mutex_sub_trajectory_queue_;
  std::mutex mutex_execute_params_queue_;

  bool initialized_ = false;

  std::map<std::string, ControllerBasePtr> controller_map_;

  std::shared_ptr<ControllerManager> controller_manager_;

  planning_scene::PlanningScenePtr initial_scene_;
};

}  // namespace task_execution
}  // namespace mimik
