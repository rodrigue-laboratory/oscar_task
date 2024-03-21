#ifndef EXECUTE_TASK_H_
#define EXECUTE_TASK_H_

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/task.h>

// Mimik Task Space
#include <mimik_task_space/controllers/controller_manager.h>

namespace controllers {

using ExecuteTaskCallback = std::function<bool(ControllerManager& controller_manager)>;
// using ExecuteTaskCallback = std::function<bool(const ros::ServiceClient& controller_manager_switch)>;

using FillExecuteTaskCallback =
    std::function<ExecuteTaskCallback(const std::string& task_id, const moveit::task_constructor::Stage* stage_ptr,
                                      const std::string& controller_name, moveit_msgs::PlanningScene& scene_msg,
                                      const moveit_task_constructor_msgs::SubTrajectory& sub_trajectory_msg)>;
/**
 * @brief Creates execution callbacks from an MTC task, based on callbacks added at runtime
 */
class ExecuteTaskManager
{
public:
  ExecuteTaskManager();

  void addCallback(const std::string& name, FillExecuteTaskCallback& callback);

  bool generateCallbacks(moveit::task_constructor::Task& task);

  const std::vector<ExecuteTaskCallback>& getExecuteCallbacks();

private:
  std::map<std::string, FillExecuteTaskCallback> fill_cb_map_;
  std::vector<ExecuteTaskCallback> execute_cb_vec_;
};

}  // namespace controllers

#endif  // EXECUTE_TASK_H_
