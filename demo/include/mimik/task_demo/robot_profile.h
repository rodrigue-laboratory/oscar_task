#pragma once

#include <string>
#include <stdexcept>
#include <algorithm>

namespace mimik {
namespace task_demo {

enum class RobotModel
{
  UR3,
  UR5,
  PANDA
};

inline RobotModel robotModelFromString(std::string s)
{
  // normalize to uppercase for robustness
  std::transform(s.begin(), s.end(), s.begin(), ::toupper);

  if (s == "UR3")
    return RobotModel::UR3;
  if (s == "UR5")
    return RobotModel::UR5;
  if (s == "PANDA")
    return RobotModel::PANDA;

  throw std::runtime_error("Invalid robot model string: " + s);
}

struct RobotProfile
{
  RobotModel model;
  std::string robot_name;
  std::string end_joint;  // e.g. "ur_wrist_3_joint" or "panda_joint7"

  // Scene placement tags (slots) that differ across robots
  std::string spreader_adapter_slot;  // e.g., "newport_tabletop/insert/NN28/from" (UR) vs "RR18/from" (Panda)
};

static RobotProfile makeProfile(const RobotModel robot_model)
{
  RobotProfile p{};
  p.model = robot_model;

  switch (robot_model)
  {
    case RobotModel::PANDA:
      p.robot_name = "Panda";
      p.end_joint = "panda_joint7";
      p.spreader_adapter_slot = "newport_tabletop/insert/RR18/from";  // Panda file uses RR18
      break;

    case RobotModel::UR3:
      p.robot_name = "UR3";
      p.end_joint = "ur_wrist_3_joint";
      p.spreader_adapter_slot = "newport_tabletop/insert/NN28/from";  // UR file: NN28
      break;

    case RobotModel::UR5:
      p.robot_name = "UR5";
      p.end_joint = "ur_wrist_3_joint";
      p.spreader_adapter_slot = "newport_tabletop/insert/NN28/from";  // UR file: NN28
      break;

    default:
      throw std::runtime_error("Invalid robot model, use UR3, UR5, or Panda");
  }

  return p;
}

}  // namespace task_demo
}  // namespace mimik
