#include <oscar/task_builder/semantic/dispense_liquid.h>

#include <oscar/task_builder/tool/udes_pipette_p200.h>
#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/semantic/frame_resolver.h>
#include <sodf/elements/container.h>
#include <oscar/task_builder/semantic/mtc_wiring.h>

namespace oscar {
namespace task_builder {
namespace semantic {

// ============================================================
// Stage Factory
// ============================================================

static moveit::task_constructor::Stage::pointer createDispenseStage(const TaskContext& ctx,
                                                                    const DispenseLiquid::Config& config)
{
  using namespace moveit::task_constructor;

  // -------------------------------------------------------
  // Simple full dispense
  // -------------------------------------------------------

  if (config.dispense_all && config.mix_cycles == 0)
  {
    // return pipette_p200::moveToSecondStop("dispense_liquid", ctx.pipette_controller_id, config.speed);
    return pipette_p200::moveToSecondStop("dispense_liquid", "", config.speed);
  }

  auto serial = std::make_unique<SerialContainer>("dispense_sequence");

  // -------------------------------------------------------
  // 1️⃣ Dispense volume
  // -------------------------------------------------------

  // serial->add(pipette_p200::dispenseVolume("dispense_liquid", ctx.pipette_controller_id, config.volume, config.speed));
  serial->add(pipette_p200::dispenseVolume("dispense_liquid", "", config.volume, config.speed));

  // -------------------------------------------------------
  // 2️⃣ Optional mixing
  // -------------------------------------------------------

  if (config.mix_cycles > 0)
  {
    std::size_t sequence = config.dispense_all ? 2 * config.mix_cycles - 1 : 2 * config.mix_cycles;

    serial->add(pipette_p200::aspirateVolume("mix_liquid", "", config.mix_volume, config.mix_speed, sequence));
    // serial->add(pipette_p200::aspirateVolume("mix_liquid", ctx.pipette_controller_id, config.mix_volume,
    //                                          config.mix_speed, sequence));
  }

  // -------------------------------------------------------
  // 3️⃣ Final full dispense
  // -------------------------------------------------------

  if (config.dispense_all && config.mix_cycles > 0)
  {
    // serial->add(pipette_p200::moveToSecondStop("dispense_liquid", ctx.pipette_controller_id, config.speed));
    serial->add(pipette_p200::moveToSecondStop("dispense_liquid", "", config.speed));
  }

  return serial;
}

// ============================================================
// Public Build
// ============================================================

void DispenseLiquid::build(moveit::task_constructor::ContainerBase& container,
                           moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                           const sodf::ObjectMap& object_map, const FrameSpec& source, const FrameSpec& target,
                           const Config& config)
{
  // ------------------------------------------------------------
  // Auto resolve Monitoring and Connect stages
  // ------------------------------------------------------------

  monitoring_stage = semantic::resolveMonitoring(container, monitoring_stage, true);

  semantic::autoInsertConnect(container, ctx);

  // -------------------------------------------------------
  // 1️⃣ Resolve semantic frames
  // -------------------------------------------------------

  auto source_resolved = semantic::resolveSourceFrame(source, object_map, ctx.eef_link);
  auto target_resolved = semantic::resolveTargetFrame(target, object_map);

  if (!target_resolved.isSodf())
  {
    throw std::runtime_error("DispenseLiquid requires target to be a SODF container");
  }

  // -------------------------------------------------------
  // 2️⃣ Compute liquid height
  // -------------------------------------------------------

  auto container_element = target_resolved.object->getElement<sodf::elements::Container>(target_resolved.element_name);
  if (!container_element)
  {
    throw std::runtime_error("DispenseLiquid requires target to be a SODF container");
  }

  double si_volume = config.volume * 0.001;

  double height = container_element->getCurrentHeight() - config.distance_below_liquid;

  FrameSpec adjusted_target = target_resolved.frame;

  if (height > 0.0)
  {
    adjusted_target.offset.translate(Eigen::Vector3d(-height, 0, 0));
  }

  // -------------------------------------------------------
  // 3️⃣ Create pipette stage
  // -------------------------------------------------------

  auto pipette_stage = createDispenseStage(ctx, config);

  // -------------------------------------------------------
  // 4️⃣ Build SceneConfig (semantic policy)
  // -------------------------------------------------------

  auto scene = buildScene(ctx, source_resolved, target_resolved, config);

  // -------------------------------------------------------
  // 5️⃣ Delegate to interaction layer
  // -------------------------------------------------------

  interaction::ApproachRetreat interaction_layer;

  interaction_layer.build(container, monitoring_stage, ctx, source_resolved.frame, adjusted_target, config.motion,
                          scene, std::move(pipette_stage));

  // -------------------------------------------------------
  // 6️⃣ Update container volume
  // -------------------------------------------------------

  container_element->removeVolume(si_volume);
}

// ============================================================
// Private Scene Builder
// ============================================================

interaction::ApproachRetreat::SceneConfig DispenseLiquid::buildScene(const TaskContext& ctx,
                                                                     const ResolvedFrame& source,
                                                                     const ResolvedFrame& target, const Config& config)
{
  interaction::ApproachRetreat::SceneConfig scene;

  const std::string& target_name = target.object_name;
  const std::string& source_name = source.object_name;

  // --------------------------------------------------
  // Allow collision BEFORE approach (liquid insertion)
  // --------------------------------------------------

  scene.allow_collision_before_approach.emplace_back(source_name, target_name);

  // --------------------------------------------------
  // Disallow collision BEFORE retreat
  // (restore normal collision behavior)
  // --------------------------------------------------

  scene.disallow_collision_before_retreat.emplace_back(source_name, target_name);

  return scene;
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
