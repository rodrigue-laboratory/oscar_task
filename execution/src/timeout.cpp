#include <oscar/task_execution/timeout.h>
#include <oscar/task_builder/timeout.h>

#include <thread>

#include <oscar/task_builder/property_helper.h>

namespace oscar {
namespace task_execution {
namespace timeout {

Timeout::Timeout() : ControllerBase(){};

bool Timeout::loadMtcParameters(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                                planning_scene::PlanningSceneConstPtr planning_scene, std::any& any_params)
{
  auto& properties = sub_trajectory.info.properties;

  double timeout;

  bool success = true;
  success &= task_builder::getPropertyValueReverse(properties, task_builder::timeout::TIMEOUT, timeout);

  if (!success)
    return false;

  any_params = timeout;

  return true;
}

bool Timeout::runMtcSolution(const std::any& any_params, ControllerManager& controller_manager)
{
  double timeout = std::any_cast<double>(any_params);
  return run(timeout);
}

bool Timeout::run(double timeout)
{
  std::cout << "Sleeping for " << timeout << "seconds..." << std::endl;

  std::this_thread::sleep_for(std::chrono::seconds(static_cast<int>(timeout)));

  return true;
}

}  // namespace timeout
}  // namespace task_execution
}  // namespace oscar
