#include <mimik/task_execution/pause.h>

#include <thread>

#include <mimik/task_builder/property_helper.h>

namespace mimik {
namespace task_execution {
namespace pause {

Pause::Pause() : ControllerBase(){};

ControllerCallback Pause::generateCallback(const SubTaskSolution& solution)
{
  /**
   * Create Callback
   */
  return [](ControllerManager& controller_manager) {
    std::cout << "Pausing system, press ENTER to continue..." << std::endl;

    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    return true;
  };
}

}  // namespace pause
}  // namespace task_execution
}  // namespace mimik
