#pragma once

#include <memory>
#include <string>

#include <moveit/task_constructor/solvers/planner_interface.h>

#include <oscar/task_builder/interaction/contact_control_strategy.h>

namespace oscar {
namespace task_builder {

/**
 * @brief Runtime execution and planning context.
 *
 * This is injected into interaction layers.
 * It contains system capabilities, not task logic.
 */
struct TaskContext
{
  // ============================================================
  // Planning
  // ============================================================

  moveit::task_constructor::solvers::PlannerInterfacePtr solver;

  std::string planning_group;
  std::string end_effector;
  std::string base_link;
  std::string eef_link;

  std::vector<std::string> eef_touch_links;

  // ============================================================
  // Optional Connect configuration
  // ============================================================

  struct ConnectConfig
  {
    std::string planning_group;
    moveit::task_constructor::solvers::PlannerInterfacePtr solver;
    double timeout = 5.0;
  } connect;

  // ============================================================
  // Strategies (behavioral engines)
  // ============================================================

  /**
   * Handles contact-control orchestration.
   * May be nullptr if contact is unsupported.
   */
  interaction::ContactControlStrategy* contact_strategy = nullptr;

  // ============================================================
  // Optional future extensions
  // ============================================================

  // Example future:
  // ExecutionStrategy* execution_strategy = nullptr;
  // CollisionStrategy* collision_strategy = nullptr;
  // GripperStrategy* gripper_strategy = nullptr;

  // ============================================================
  // Helper
  // ============================================================

  bool supportsContact() const
  {
    return contact_strategy != nullptr;
  }
};

}  // namespace task_builder
}  // namespace oscar
