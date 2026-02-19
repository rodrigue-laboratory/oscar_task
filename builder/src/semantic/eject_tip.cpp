#include <oscar/task_builder/semantic/eject_tip.h>

#include <oscar/task_builder/tool/udes_pipette_p200.h>
#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/semantic/frame_resolver.h>
#include <oscar/task_builder/semantic/mtc_wiring.h>

namespace oscar {
namespace task_builder {
namespace semantic {

// ============================================================
// Public Build
// ============================================================

void EjectTip::build(moveit::task_constructor::ContainerBase& container,
                     moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                     sodf::ObjectMap& object_map, const FrameSpec& source, const FrameSpec& target,
                     const Config& config)
{
  // ------------------------------------------------------------
  // Auto resolve Monitoring and Connect stages
  // ------------------------------------------------------------

  monitoring_stage = semantic::resolveMonitoring(container, monitoring_stage, true);

  semantic::autoInsertConnect(container, ctx);
  // ------------------------------------------------------------
  // 1️⃣ Resolve semantic frames
  // ------------------------------------------------------------

  auto source_resolved = semantic::resolveSourceFrame(source, object_map, ctx.eef_link);
  auto target_resolved = semantic::resolveTargetFrame(target, object_map);

  if (!source_resolved.isSodf())
  {
    throw std::runtime_error("EjectTip requires source (tip) to be a SODF object");
  }

  if (!target_resolved.isSodf())
  {
    throw std::runtime_error("EjectTip requires target (bin) to be a SODF object");
  }

  // ------------------------------------------------------------
  // 2️⃣ Create eject controller stage
  // ------------------------------------------------------------

  // auto eject_stage = pipette_p200::ejectTip("eject_tip", ctx.pipette_controller_id,
  //                                           0.01);  // sensible default ejection duration
  auto eject_stage = pipette_p200::ejectTip("eject_tip", "",
                                            0.01);  // sensible default ejection duration

  // ------------------------------------------------------------
  // 3️⃣ Build scene policy
  // ------------------------------------------------------------

  auto scene = buildScene(ctx, source_resolved, target_resolved, config);

  // ------------------------------------------------------------
  // 4️⃣ Delegate to interaction layer
  // ------------------------------------------------------------

  interaction::ApproachRetreat interaction_layer;

  interaction_layer.build(container, monitoring_stage, ctx, source_resolved.frame, target_resolved.frame, config.motion,
                          scene, std::move(eject_stage));
}

// ============================================================
// Private Scene Builder
// ============================================================

interaction::ApproachRetreat::SceneConfig EjectTip::buildScene(const TaskContext& ctx, const ResolvedFrame& source,
                                                               const ResolvedFrame& target, const Config& config)
{
  interaction::ApproachRetreat::SceneConfig scene;

  const std::string& tip_name = source.object_name;
  const std::string& bin_name = target.object_name;

  // --------------------------------------------------
  // Allow collision BEFORE approach (tip enters bin)
  // --------------------------------------------------

  scene.allow_collision_before_approach.emplace_back(tip_name, bin_name);

  // --------------------------------------------------
  // Detach tip AFTER approach
  // --------------------------------------------------

  scene.detach_after_approach.emplace_back(tip_name, ctx.eef_link);

  scene.remove_after_approach.emplace_back(tip_name);

  // --------------------------------------------------
  // Restore collision BEFORE retreat
  // --------------------------------------------------

  scene.disallow_collision_before_retreat.emplace_back(tip_name, bin_name);

  return scene;
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
