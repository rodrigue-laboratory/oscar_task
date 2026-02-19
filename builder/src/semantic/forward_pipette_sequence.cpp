#include <oscar/task_builder/semantic/forward_pipette_sequence.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/connect.h>
#include <oscar/task_builder/semantic/mtc_wiring.h>

namespace oscar {
namespace task_builder {
namespace semantic {

static moveit::task_constructor::Stage::pointer makeConnect(const oscar::task_builder::TaskContext& ctx,
                                                            double timeout = 5.0)
{
  using namespace moveit::task_constructor;

  auto connect = std::make_unique<stages::Connect>(
      "connect", stages::Connect::GroupPlannerVector{ { ctx.planning_group, ctx.solver } });

  connect->setTimeout(timeout);
  connect->properties().configureInitFrom(Stage::PARENT);

  return connect;
}

void ForwardPipetteSequence::build(moveit::task_constructor::ContainerBase& container,
                                   moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                                   sodf::ObjectMap& object_map,

                                   const FrameSpec& tip_source, const FrameSpec& tip_target,

                                   const FrameSpec& liquid_source, const FrameSpec& liquid_target,

                                   const FrameSpec& dispense_source, const FrameSpec& dispense_target,

                                   const FrameSpec& eject_source, const FrameSpec& eject_target,

                                   const Config& config)
{
  using namespace moveit::task_constructor;

  // ------------------------------------------------------------
  // 1️⃣ Create composite serial container
  // ------------------------------------------------------------

  auto sequence = std::make_unique<SerialContainer>("forward_pipette_sequence");

  sequence->setProperty("group", ctx.planning_group);
  sequence->setProperty("eef", ctx.end_effector);

  // ------------------------------------------------------------
  // Auto resolve Monitoring and Connect stages
  // ------------------------------------------------------------

  monitoring_stage = semantic::resolveMonitoring(container, monitoring_stage, true);

  semantic::autoInsertConnect(container, ctx);

  // ------------------------------------------------------------
  // 2️⃣ Insert tip
  // ------------------------------------------------------------

  if (config.do_insert)
  {
    InsertTip::build(*sequence, monitoring_stage, ctx, object_map, tip_source, tip_target, config.insert);
    monitoring_stage = nullptr;  // subsequent semantics auto-deduce
  }

  // ------------------------------------------------------------
  // 3️⃣ Aspirate liquid
  // ------------------------------------------------------------

  if (config.do_aspirate)
  {
    AspirateLiquid::build(*sequence, monitoring_stage, ctx, object_map, liquid_source, liquid_target, config.aspirate);
    monitoring_stage = nullptr;  // subsequent semantics auto-deduce
  }

  // ------------------------------------------------------------
  // 4️⃣ Dispense liquid
  // ------------------------------------------------------------

  if (config.do_dispense)
  {
    DispenseLiquid::build(*sequence, monitoring_stage, ctx, object_map, dispense_source, dispense_target,
                          config.dispense);
    monitoring_stage = nullptr;  // subsequent semantics auto-deduce
  }

  // ------------------------------------------------------------
  // 5️⃣ Eject tip
  // ------------------------------------------------------------

  if (config.do_eject)
  {
    EjectTip::build(*sequence, monitoring_stage, ctx, object_map, eject_source, eject_target, config.eject);
    monitoring_stage = nullptr;  // subsequent semantics auto-deduce
  }

  // ------------------------------------------------------------
  // 6️⃣ Add composite to parent container
  // ------------------------------------------------------------

  container.add(std::move(sequence));
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
