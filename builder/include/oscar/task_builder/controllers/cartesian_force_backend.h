#pragma once

#include <memory>

#include <oscar/task_builder/controllers/force_command.h>
#include <oscar/task_builder/stage_wrapper.h>

namespace oscar {
namespace task_builder {
namespace controllers {

/**
 * @brief Abstract backend interface for Cartesian force control.
 *
 * This interface represents a stateful Cartesian force controller
 * (e.g., FZI controller, impedance backend, simulation backend).
 *
 * The lifecycle is:
 *
 *   start()  → enables force control mode and sends initial wrench
 *   stop()   → disables force control mode
 *
 * Implementations are responsible for injecting MTC properties,
 * creating StageCallbacks, or adding NoOp stages as needed.
 */
class CartesianForceBackend
{
public:
  virtual ~CartesianForceBackend() = default;

  /**
   * @brief Start force control.
   *
   * Injects the necessary stages or callbacks into the given wrapper
   * to enable force control and send the desired wrench.
   *
   * @param wrapper Stage wrapper where control logic is injected
   * @param command Generic Cartesian force command
   */
  virtual void start(StageWrapper* wrapper, const ForceCommand& command) = 0;

  /**
   * @brief Stop force control.
   *
   * Injects the necessary stages or callbacks to disable
   * the Cartesian force controller.
   *
   * @param wrapper Stage wrapper where stop logic is injected
   */
  virtual void stop(StageWrapper* wrapper) = 0;
};

}  // namespace controllers
}  // namespace task_builder
}  // namespace oscar
