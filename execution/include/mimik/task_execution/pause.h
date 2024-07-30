#pragma once

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {
namespace pause {

class Pause : public ControllerBase
{
public:
  Pause();

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;
};

}  // namespace pause
}  // namespace task_execution
}  // namespace mimik
