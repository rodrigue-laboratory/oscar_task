#include <oscar/task_builder/semantic/aspirate_liquid.h>

#include <oscar/task_builder/tool/udes_pipette_p200.h>
#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/semantic/frame_resolver.h>
#include <sodf/elements/container.h>
#include <oscar/task_builder/semantic/mtc_wiring.h>

namespace oscar {
namespace task_builder {
namespace semantic {

// ============================================================
// Public Build
// ============================================================

void AspirateLiquid::build(moveit::task_constructor::ContainerBase& container,
                           moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                           sodf::ObjectMap& object_map, const FrameSpec& source, const FrameSpec& target,
                           const Config& config)
{
  // ------------------------------------------------------------
  // Auto resolve Monitoring and Connect stages
  // ------------------------------------------------------------

  monitoring_stage = semantic::resolveMonitoring(container, monitoring_stage, true);
  semantic::autoInsertConnect(container, ctx);

  // -------------------------------------------------------
  // Resolve semantic frames
  // -------------------------------------------------------

  auto source_resolved = semantic::resolveSourceFrame(source, object_map, ctx.eef_link);
  auto target_resolved = semantic::resolveTargetFrame(target, object_map);

  printResolvedFrame("SOURCE", source_resolved);
  printResolvedFrame("TARGET", target_resolved);

  if (!target_resolved.isSodf())
  {
    throw std::runtime_error("AspirateLiquid requires target to be a SODF container");
  }

  // -------------------------------------------------------
  // Compute liquid height from SODF container
  // -------------------------------------------------------

  auto container_element = target_resolved.object->getElement<sodf::elements::Container>(target_resolved.element_name);
  if (!container_element)
  {
    throw std::runtime_error("AspirateLiquid requires target to be a SODF container");
  }

  double si_volume = config.volume * 0.001;
  double height = container_element->getHeightFromRemovingVolume(si_volume) - config.distance_below_liquid;

  FrameSpec adjusted_target = target_resolved.frame;

  if (height > 0.0)
  {
    adjusted_target.offset.translate(Eigen::Vector3d(-height, 0, 0));
  }

  // -------------------------------------------------------
  // Create pipette stage
  // -------------------------------------------------------

  auto pipette_stage =
      pipette_p200::aspirateVolume("aspirate_liquid", "", config.volume, config.speed, config.mix_cycles);
  // auto pipette_stage = pipette_p200::aspirateVolume("aspirate_liquid", ctx.pipette_controller_id, config.volume,
  //                                                   config.speed, config.mix_cycles);

  // -------------------------------------------------------
  // Build SceneConfig (semantic policy)
  // -------------------------------------------------------

  auto scene = buildScene(ctx, source_resolved, target_resolved, config);

  // -------------------------------------------------------
  // Delegate to interaction layer
  // -------------------------------------------------------

  interaction::ApproachRetreat interaction_layer;

  interaction_layer.build(container, monitoring_stage, ctx, source_resolved.frame, adjusted_target, config.motion,
                          scene, std::move(pipette_stage));

  // -------------------------------------------------------
  // Update liquid volume
  // -------------------------------------------------------

  container_element->removeVolume(si_volume);
}

// ============================================================
// Private Scene Builder
// ============================================================

interaction::ApproachRetreat::SceneConfig AspirateLiquid::buildScene(const TaskContext& ctx,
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
