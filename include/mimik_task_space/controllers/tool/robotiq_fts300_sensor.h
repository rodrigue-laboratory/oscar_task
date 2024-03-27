#ifndef ROBOTIQ_FTS300_SENSOR_H_
#define ROBOTIQ_FTS300_SENSOR_H_

#include <ros/ros.h>

// Mimik Task Space
#include <mimik_task_space/controllers/controller_base.h>

namespace controllers {

class RobotiqFTS300SensorTare : public ControllerBase
{
public:
  RobotiqFTS300SensorTare(ros::NodeHandle& nh, const std::string& server_name);

  ExecuteTaskCallback generateCallback(const SubTaskSolution& sub_solution) override;

private:
  const std::string server_name_;

  std::shared_ptr<ros::ServiceClient> service_client_ft_sensor_;
};

}  // namespace controllers

#endif  // ROBOTIQ_FTS300_SENSOR_H_
