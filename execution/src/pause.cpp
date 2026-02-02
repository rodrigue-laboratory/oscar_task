#include <oscar/task_execution/pause.h>

#include <thread>

#include <oscar/task_builder/property_helper.h>

namespace oscar {
namespace task_execution {
namespace pause {

Pause::Pause() : ControllerBase(){};

bool Pause::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                              planning_scene::PlanningSceneConstPtr planning_scene, std::any& parameters)
{
  return true;
}

bool Pause::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  return run();
}

bool Pause::run()
{
  std::cout << "Pausing system, press ENTER to continue..." << std::endl;

  std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

  return true;
}

}  // namespace pause
}  // namespace task_execution
}  // namespace oscar
