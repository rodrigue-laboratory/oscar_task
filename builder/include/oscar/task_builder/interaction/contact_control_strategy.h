#pragma once

#include <oscar/task_builder/stage_wrapper.h>
#include <oscar/task_builder/interaction/contact_config.h>

namespace oscar {
namespace task_builder {
namespace interaction {

/**
 * @brief Strategy interface for contact-control orchestration.
 *
 * This layer translates high-level contact behavior (ContactConfig)
 * into backend-specific controller operations.
 *
 * It does NOT know about Insert, Aspirate, Pipette, etc.
 * It does NOT know about application logic.
 */
class ContactControlStrategy
{
public:
  virtual ~ContactControlStrategy() = default;

  /**
   * @brief Wrap the approach phase with contact control.
   *
   * Typical behavior:
   * - Zero sensor
   * - Start force controller
   * - Send wrench
   * - Inject feedback condition
   * - Stop controller
   */
  virtual void wrapApproach(StageWrapper* wrapper, const ContactConfig& config) = 0;

  /**
   * @brief Wrap the retreat phase with contact logic.
   *
   * Typical behavior:
   * - Start controller (optional)
   * - Apply inverted force
   * - Reset wrench
   * - Stop controller
   */
  virtual void wrapRetreat(StageWrapper* wrapper, const ContactConfig& config) = 0;

  /**
   * @brief Optional capability query.
   *
   * Allows interaction layer to check if a specific
   * ContactConfig is supported.
   */
  virtual bool supports(const ContactConfig&) const
  {
    return true;
  }
};

}  // namespace interaction
}  // namespace task_builder
}  // namespace oscar
