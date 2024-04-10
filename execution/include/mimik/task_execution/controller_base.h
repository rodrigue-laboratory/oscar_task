#pragma once

#include <functional>

#include <moveit/macros/class_forward.h>

#include <mimik/task_execution/controller_manager.h>

#include <mimik/task_execution/sub_task.h>

namespace mimik {
namespace task_execution {

using ControllerCallback = std::function<bool(ControllerManager&)>;

MOVEIT_CLASS_FORWARD(ControllerBase);
class ControllerBase
{
public:
  ControllerBase(){};

  virtual ControllerCallback generateCallback(const SubTaskSolution& solution) = 0;
};

}  // namespace task_execution
}  // namespace mimik
