#pragma once

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {
namespace timeout {

class Timeout : public ControllerBase
{
public:
  Timeout();

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;
};

}  // namespace timeout
}  // namespace task_execution
}  // namespace mimik
