#include <oscar/task_execution/controller_manager.h>

#include <controller_manager_msgs/SwitchController.h>
#include <controller_manager_msgs/ListControllers.h>

namespace oscar {
namespace task_execution {

ControllerManager::ControllerManager(ros::NodeHandle& nh, const std::string& switch_controller_topic,
                                     const std::string& list_controllers_topic)
{
  switch_service_ = nh.serviceClient<controller_manager_msgs::SwitchController>(switch_controller_topic);
  list_service_ = nh.serviceClient<controller_manager_msgs::ListControllers>(list_controllers_topic);
}

bool ControllerManager::init()
{
  if (initialized_)
  {
    ROS_ERROR("Controller manager is already initialized");
    return false;
  }

  initialized_ = false;

  bool service_exists = true;

  service_exists &= switch_service_.waitForExistence(ros::Duration(1));
  service_exists &= list_service_.waitForExistence(ros::Duration(1));

  if (!service_exists)
  {
    ROS_ERROR("Controller manager services does not exists");
    return initialized_;
  }

  // get current active controllers
  controller_manager_msgs::ListControllers list_msg;
  if (!list_service_.call(list_msg))
  {
    ROS_FATAL("Cannot list controllers");
    return initialized_;
  }

  // store running controllers
  for (const auto& ctrl : list_msg.response.controller)
  {
    if (ctrl.state.compare("running") == 0)
      running_set_.insert(ctrl.name);
  }

  initialized_ = true;
  return initialized_;
}

bool ControllerManager::startController(const std::string& controller)
{
  return startControllers({ controller });
}

bool ControllerManager::startControllers(const std::vector<std::string>& controllers)
{
  if (!initialized_)
  {
    ROS_ERROR("Controller manager not initialized");
    return false;
  }

  controller_manager_msgs::SwitchController switch_msg;
  for (const auto& controller : controllers)
  {
    // only start inactive controllers
    if (running_set_.find(controller) == running_set_.end())
      switch_msg.request.start_controllers.push_back(controller);

    // erase controller, so it isin't stopped in the next sequence
    last_running_set_.erase(controller);
  }

  // stop previous controllers that have not been started
  for (const auto& controller : last_running_set_)
    switch_msg.request.stop_controllers.push_back(controller);

  // switch controllers
  switch_msg.request.strictness = switch_msg.request.STRICT;
  switch_msg.request.timeout = 2;
  if (!switch_service_.call(switch_msg))
  {
    ROS_FATAL("Cannot switch controllers");
    return false;
  }

  // update running controllers
  for (const auto& controller : switch_msg.request.stop_controllers)
    running_set_.erase(controller);

  for (const auto& controller : switch_msg.request.start_controllers)
    running_set_.insert(controller);

  // update last running controllers
  last_running_set_.clear();
  for (const auto& controller : controllers)
    last_running_set_.insert(controller);

  return true;
}

bool ControllerManager::stopController(const std::string& controller)
{
  return stopControllers({ controller });
}

bool ControllerManager::stopControllers(const std::vector<std::string>& controllers)
{
  if (!initialized_)
  {
    ROS_ERROR("Controller manager not initialized");
    return false;
  }

  controller_manager_msgs::SwitchController switch_msg;
  for (const auto& controller : controllers)
  {
    // only remove running controllers
    if (running_set_.find(controller) != running_set_.end())
      switch_msg.request.stop_controllers.push_back(controller);
  }

  // switch controllers
  switch_msg.request.strictness = switch_msg.request.STRICT;
  switch_msg.request.timeout = 2;
  if (!switch_service_.call(switch_msg))
  {
    ROS_FATAL("Cannot switch controllers");
    return false;
  }

  // update running and last running controllers
  for (const auto& controller : controllers)
  {
    running_set_.erase(controller);
    last_running_set_.erase(controller);
  }

  return true;
}

}  // namespace task_execution
}  // namespace oscar
