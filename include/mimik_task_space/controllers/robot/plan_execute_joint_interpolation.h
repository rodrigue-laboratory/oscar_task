#ifndef PLAN_EXECUTE_JOINT_INTERPOLATION_H_
#define PLAN_EXECUTE_JOINT_INTERPOLATION_H_

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>
#include <mimik_task_space/controllers/execute_task.h>

#include <ros/service_client.h>

namespace controllers {

class MoveToJointEndTrajectory : public ControllerBase
{
public:
  MoveToJointEndTrajectory(std::shared_ptr<controllers::ExecuteTaskManager> task_manager,
                           const std::string& post_execute_controller_id);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  std::shared_ptr<controllers::ExecuteTaskManager> task_manager_;

  const std::string post_execute_controller_id_;

  double timeout_ = 2;

  ros::ServiceClient client_;
};

}  // namespace controllers

#endif  // PLAN_EXECUTE_JOINT_INTERPOLATION_H_
