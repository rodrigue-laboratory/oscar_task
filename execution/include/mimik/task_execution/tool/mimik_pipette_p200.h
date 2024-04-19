#pragma once

#include <ros/ros.h>

#include <mimik/task_execution/controller_base.h>

#include <ros_robotic_tools/PipetteCommandAction.h>

namespace mimik {
namespace task_execution {

class MimikPipetteP200 : public ControllerBase
{
public:
  MimikPipetteP200(const std::string& server_name);

  ControllerCallback generateCallback(const SubTaskSolution& solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<ros_robotic_tools::PipetteCommandAction>> action_client_;
};

}  // namespace task_execution
}  // namespace mimik
