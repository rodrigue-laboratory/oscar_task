#ifndef EXECUTE_TASK_H_
#define EXECUTE_TASK_H_

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/task.h>

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>
#include <mimik_task_space/controllers/execute_task_callback.h>

namespace controllers {

/**
 * @brief Creates execution callbacks from an MTC task, based on callbacks added at runtime
 */
class ExecuteTaskManager
{
public:
  ExecuteTaskManager();

  void addController(const std::string& id, ControllerBase& controller_base);

  std::vector<std::pair<std::string, ExecuteTaskCallback>> generateCallbacks(moveit::task_constructor::Task& task);

  bool execute(const std::vector<std::pair<std::string, ExecuteTaskCallback>>& callbacks);

private:
  std::map<std::string, ControllerBase&> controller_map_;
};

}  // namespace controllers

#endif  // EXECUTE_TASK_H_
