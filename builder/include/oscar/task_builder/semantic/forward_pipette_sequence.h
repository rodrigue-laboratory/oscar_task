#pragma once

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stage.h>

#include <oscar/task_builder/context/task_context.h>
#include <oscar/task_builder/semantic/insert_tip.h>
#include <oscar/task_builder/semantic/aspirate_liquid.h>
#include <oscar/task_builder/semantic/dispense_liquid.h>
#include <oscar/task_builder/semantic/eject_tip.h>

namespace oscar {
namespace task_builder {
namespace semantic {

class ForwardPipetteSequence
{
public:
  // ============================================================
  // Config
  // ============================================================

  struct Config
  {
    // ----------------------------------------------------------
    // Sub-configurations (inherit their defaults)
    // ----------------------------------------------------------

    InsertTip::Config insert{};
    AspirateLiquid::Config aspirate{};
    DispenseLiquid::Config dispense{};
    EjectTip::Config eject{};

    // ----------------------------------------------------------
    // Enable / Disable steps
    // ----------------------------------------------------------

    bool do_insert = true;
    bool do_aspirate = true;
    bool do_dispense = true;
    bool do_eject = true;

    // ----------------------------------------------------------
    // Composite-level defaults
    // ----------------------------------------------------------

    Config()
    {
      // Sensible default example:
      // Forward pipette typically:
      // - Use contact for aspirate
      // - Use contact for dispense

      aspirate.allow_contact = true;
      dispense.allow_contact = true;

      // Example: slightly increase retreat after dispense
    }
  };

  // ============================================================
  // Build
  // ============================================================

  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                    sodf::ObjectMap& object_map,

                    const FrameSpec& tip_source, const FrameSpec& tip_target,

                    const FrameSpec& liquid_source, const FrameSpec& liquid_target,

                    const FrameSpec& dispense_source, const FrameSpec& dispense_target,

                    const FrameSpec& eject_source, const FrameSpec& eject_target,

                    const Config& config = Config());
};

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
