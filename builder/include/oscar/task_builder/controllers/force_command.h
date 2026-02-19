#pragma once

#include <Eigen/Core>
#include <string>

namespace oscar {
namespace task_builder {
namespace controllers {

/**
 * @brief Generic Cartesian force control command.
 *
 * This struct represents the physical intent of a force-controlled
 * Cartesian motion. It is hardware-agnostic and backend-independent.
 *
 * A backend (e.g., FZI, impedance, simulation) is responsible for
 * converting this command into concrete controller-specific messages.
 */
struct ForceCommand
{
  // ------------------------------------------------------------
  // Target wrench (desired steady-state wrench)
  // ------------------------------------------------------------

  Eigen::Vector3d target_force = Eigen::Vector3d::Zero();   // [N]
  Eigen::Vector3d target_torque = Eigen::Vector3d::Zero();  // [Nm]

  // ------------------------------------------------------------
  // Stop condition threshold (optional)
  //
  // If non-zero, backend may use this to stop force control
  // when measured wrench reaches this value.
  // ------------------------------------------------------------

  Eigen::Vector3d goal_force = Eigen::Vector3d::Zero();   // [N]
  Eigen::Vector3d goal_torque = Eigen::Vector3d::Zero();  // [Nm]

  // ------------------------------------------------------------
  // Controller tuning parameters
  // ------------------------------------------------------------

  double error_scale = 1.0;  // General controller scaling

  // Optional per-axis PD gains (backend may ignore if unsupported)
  struct PDGains
  {
    double p = 0.0;
    double d = 0.0;
  };

  struct SpatialPD
  {
    PDGains trans_x;
    PDGains trans_y;
    PDGains trans_z;

    PDGains rot_x;
    PDGains rot_y;
    PDGains rot_z;
  };

  SpatialPD gains;

  // ------------------------------------------------------------
  // Reference frame in which wrench is expressed
  // ------------------------------------------------------------

  std::string reference_frame;

  // ------------------------------------------------------------
  // Optional flags
  // ------------------------------------------------------------

  bool use_goal_force_stop = false;  // enable threshold-based stop
};

}  // namespace controllers
}  // namespace task_builder
}  // namespace oscar
