#pragma once

#include <string>

namespace mimik {
namespace task_builder {

struct FZICartesianForceControllerID
{
  std::string start;
  std::string send_wrench;
  std::string stop;
};

struct CartesianFeedbackID
{
  std::string start;
  std::string send_goal;
  std::string stop;
};

struct MoveToSolutionID
{
  std::string end_trajectory;
};

struct JointPositionControllerID
{
  std::string controller;
};

struct RobotSetPayloadID
{
  std::string send_command;
};

struct RobotiqGripper2f140ID
{
  std::string send_command;
};

struct RobotiqSensorFT300ID
{
  std::string send_command;
};

struct MimikPipetteP200ControllerID
{
  std::string send_command;
};

}  // namespace task_builder
}  // namespace mimik
