#pragma once

#include <control_msgs/Robotiq2fGripperCommandAction.h>

#include <mimik/task_execution/controller_base.h>

namespace mimik {
namespace task_execution {

class RobotiqGripper2f140 : public ControllerBase
{
public:
  RobotiqGripper2f140(const std::string& server_name);

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> action_client_;
};

}  // namespace task_execution
}  // namespace mimik
