#pragma once

#include <Eigen/Geometry>
#include <optional>
#include <string>

namespace oscar {
namespace task_builder {
namespace interaction {

/**
 * @brief Describes a generic contact-control behavior.
 *
 * This is a high-level behavioral configuration.
 * It does NOT depend on any specific controller backend (FZI, UR, etc).
 *
 * It is interpreted by a ContactControlStrategy.
 */
struct ContactConfig
{
  // ============================================================
  // Controller behavior tuning
  // ============================================================

  /// Scaling applied to Cartesian error (if supported by backend)
  double error_scale = 0.1;

  /// Target force along contact axis (usually +X of approach frame)
  double target_force = 10.0;

  /// Threshold for force feedback to stop approach
  std::optional<double> force_feedback_threshold;

  // ============================================================
  // Optional pose-based feedback stop condition
  // ============================================================

  /// If true, stop based on relative pose instead of force
  bool use_pose_feedback = false;

  /// Target relative X displacement (used if pose feedback enabled)
  std::optional<double> pose_feedback_x;

  // ============================================================
  // Frames and offsets
  // ============================================================

  /// Frame in which contact is expressed (e.g., target subframe)
  std::string contact_frame;

  /// Base link of Cartesian controller
  std::string base_link;

  /// End-effector link used by controller
  std::string eef_link;

  /// Offset applied to base
  Eigen::Isometry3d offset_base = Eigen::Isometry3d::Identity();

  /// Offset applied to end-effector
  Eigen::Isometry3d offset_eef = Eigen::Isometry3d::Identity();

  // ============================================================
  // Optional retreat behavior
  // ============================================================

  /// If true, invert target force for retreat phase
  bool invert_force_for_retreat = true;

  /// Optional wrench reset after contact
  bool reset_wrench_after_stop = true;
};

}  // namespace interaction
}  // namespace task_builder
}  // namespace oscar
