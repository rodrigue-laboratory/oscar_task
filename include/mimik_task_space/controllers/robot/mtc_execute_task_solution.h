#ifndef MTC_EXECUTE_TASK_SOLUTION_H_
#define MTC_EXECUTE_TASK_SOLUTION_H_

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>

#include <moveit_task_constructor_msgs/ExecuteTaskSolutionAction.h>

namespace controllers {

class MtcExecuteTaskSolution : public ControllerBase
{
public:
  MtcExecuteTaskSolution(const std::string& controller_name, const std::string& server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string controller_name_;
  const std::string server_name_;

  std::shared_ptr<actionlib::SimpleActionClient<moveit_task_constructor_msgs::ExecuteTaskSolutionAction>> action_client_;
};

}  // namespace controllers

#endif  // MTC_EXECUTE_TASK_SOLUTION_H_
