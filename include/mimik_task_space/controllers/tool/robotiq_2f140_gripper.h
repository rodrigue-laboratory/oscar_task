#ifndef ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_
#define ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_

#include <control_msgs/Robotiq2fGripperCommandAction.h>

// Mimik Task Space
#include <mimik_task_space/controllers/execute_task.h>

#include <mimik_task_space/controllers/controller_base.h>

namespace controllers {

class Robotiq2f140Gripper : public ControllerBase
{
public:
  Robotiq2f140Gripper(const std::string& server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<control_msgs::Robotiq2fGripperCommandAction>> action_client_;
};

}  // namespace controllers

#endif  // ROBOTIQ_2F140_GRIPPER_CONTROLLER_H_
