#include <mimik/task_execution/pause.h>

#include <thread>

#include <mimik/task_builder/property_helper.h>

namespace mimik {
namespace task_execution {
namespace pause {

Pause::Pause() : ControllerBase(){};

bool Pause::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  /**
   * Create Callback
   */
  std::cout << "Pausing system, press ENTER to continue..." << std::endl;

  std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

  return true;
}

}  // namespace pause
}  // namespace task_execution
}  // namespace mimik
