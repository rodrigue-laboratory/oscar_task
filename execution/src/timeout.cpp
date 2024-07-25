#include <mimik/task_execution/timeout.h>
#include <mimik/task_builder/timeout.h>

#include <thread>

#include <mimik/task_builder/property_helper.h>

namespace mimik {
namespace task_execution {
namespace timeout {

Timeout::Timeout() : ControllerBase(){};

ControllerCallback Timeout::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Prepare Parameters
   */

  double timeout;

  if (!task_builder::getPropertyValue(*solution.stage_ptr, task_builder::timeout::TIMEOUT, timeout))
    return nullptr;

  /**
   * Create Callback
   */
  return [timeout](ControllerManager& controller_manager) {
    std::cout << "Sleeping for " << timeout << "seconds..." << std::endl;

    std::this_thread::sleep_for(std::chrono::seconds(static_cast<int>(timeout)));

    return true;
  };
}

}  // namespace timeout
}  // namespace task_execution
}  // namespace mimik
