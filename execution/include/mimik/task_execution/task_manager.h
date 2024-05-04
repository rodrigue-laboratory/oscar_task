#pragma once

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/task.h>
#include <moveit/macros/class_forward.h>

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {

using ControllerCallbackPair = std::pair<std::string, ControllerCallback>;

/**
 * @brief Creates execution callbacks from an MTC task, based on callbacks added at runtime
 */
MOVEIT_CLASS_FORWARD(TaskManager);
class TaskManager
{
public:
  TaskManager();

  void addController(const std::string& id, ControllerBasePtr controller);

  std::vector<ControllerCallbackPair> generateCallbacks(moveit::task_constructor::Task& task,
                                                        planning_scene::PlanningScenePtr start_scene = nullptr,
                                                        bool skip_1st_diff = false);

  bool execute(const std::vector<ControllerCallbackPair>& callbacks);

private:
  bool initialized_ = false;

  std::map<std::string, ControllerBasePtr> controller_map_;

  std::shared_ptr<ControllerManager> controller_manager_;
};

}  // namespace task_execution
}  // namespace mimik
