#include <mimik/task_execution/timeout.h>
#include <mimik/task_builder/timeout.h>

#include <thread>

#include <mimik/task_builder/property_helper.h>

namespace mimik {
namespace task_execution {
namespace timeout {

Timeout::Timeout() : ControllerBase(){};

bool Timeout::run(const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory,
                  planning_scene::PlanningSceneConstPtr planning_scene, ControllerManager& controller_manager)
{
  auto& properties = sub_trajectory.info.properties;

  /**
   * Prepare Parameters
   */

  double timeout;

  if (!task_builder::getPropertyValueReverse(properties, task_builder::timeout::TIMEOUT, timeout))
    return false;

  /**
   * Create Callback
   */
  std::cout << "Sleeping for " << timeout << "seconds..." << std::endl;

  std::this_thread::sleep_for(std::chrono::seconds(static_cast<int>(timeout)));

  return true;
}

}  // namespace timeout
}  // namespace task_execution
}  // namespace mimik
