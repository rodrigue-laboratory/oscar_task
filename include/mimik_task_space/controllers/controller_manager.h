#ifndef CONTROLLER_MANAGER_H_
#define CONTROLLER_MANAGER_H_

// ROS
#include <ros/ros.h>

// Action Lib
#include <actionlib/client/simple_action_client.h>

namespace controllers {
/**
 * @brief
 */
class ControllerManager
{
public:
  ControllerManager(ros::NodeHandle& node,
                    const std::string& switch_controller_topic = "/controller_manager/switch_controller",
                    const std::string& list_controllers_topic = "/controller_manager/list_controllers");

  bool init();

  // start requested controller/s and stop previous running controllers
  bool startController(const std::string& controller);
  bool startControllers(const std::vector<std::string>& controllers);

  // stop requested controller/s
  bool stopController(const std::string& controller);
  bool stopControllers(const std::vector<std::string>& controllers);

private:
  bool initialized_ = false;

  ros::ServiceClient switch_service_;
  ros::ServiceClient list_service_;

  std::set<std::string> running_set_;
  std::set<std::string> last_running_set_;
};

}  // namespace controllers

#endif  // CONTROLLER_MANAGER_H_
