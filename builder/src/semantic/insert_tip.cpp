#include <oscar/task_builder/semantic/insert_tip.h>
#include <cmath>
#include "eigen_conversions/eigen_msg.h"
#include "oscar/task_builder/motion/approach_retreat.h"
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <oscar/task_builder/definitions.h>
#include <oscar/task_builder/semantic/mtc_wiring.h>

namespace oscar {
namespace task_builder {
namespace semantic {

void InsertTip::build(moveit::task_constructor::ContainerBase& container,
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
  // Resolve frames (SODF)
  // ------------------------------------------------------------

  auto source_resolved = semantic::resolveSourceFrame(source, object_map, ctx.eef_link);
  auto target_resolved = semantic::resolveTargetFrame(target, object_map);

  printResolvedFrame("SOURCE", source_resolved);
  printResolvedFrame("TARGET", target_resolved);

  // ------------------------------------------------------------
  // Build Scene Config
  // ------------------------------------------------------------

  auto scene = buildScene(ctx, source_resolved, target_resolved);

  // ------------------------------------------------------------
  // Call interaction layer
  // ------------------------------------------------------------

  interaction::ApproachRetreat interaction_layer;

  interaction_layer.build(container, monitoring_stage, ctx, source_resolved.frame, target_resolved.frame, config.motion,
                          scene);
}

interaction::ApproachRetreat::SceneConfig InsertTip::buildScene(const TaskContext& ctx,
                                                                const semantic::ResolvedFrame& source,
                                                                const semantic::ResolvedFrame& target)
{
  interaction::ApproachRetreat::SceneConfig scene;

  if (!target.isSodf())
    return scene;

  const std::string& target_name = target.object_name;
  const std::string& source_name = source.object_name;

  // --------------------------------------------------
  // Allow collision BEFORE approach
  // --------------------------------------------------

  if (target.object->parent())
  {
    scene.allow_collision_before_approach.emplace_back(target.object->parent()->id(), target_name);
  }

  for (const auto& link : ctx.eef_touch_links)
  {
    scene.allow_collision_before_approach.emplace_back(target_name, link);
  }

  // --------------------------------------------------
  // Attach target AFTER approach
  // --------------------------------------------------

  if (!source_name.empty())
  {
    scene.attach_after_approach.emplace_back(target_name, source_name);

    updateChildTransformForAttachment(source.object, target.object, target.element_name, source.frame.offset);

    sodf::reparent(target.object, source.object);
  }

  // --------------------------------------------------
  // Attach children automatically
  // --------------------------------------------------

  for (const auto& child : target.object->children())
  {
    scene.attach_after_approach.emplace_back(child->id(), source_name);
    {
      auto parent = source.object;

      Eigen::Isometry3d T_root_child = child->displayInRootEigen("root");

      Eigen::Isometry3d T_root_parent = parent->displayInRootEigen("root");

      Eigen::Isometry3d T_parent_child = T_root_parent.inverse() * T_root_child;

      child->setTransform(sodf::geometry::Transform(T_parent_child, parent->id(), child->id()));

      sodf::reparent(child, parent);
    }
  }

  // --------------------------------------------------
  // Disallow collision AFTER retreat
  // --------------------------------------------------

  if (target.object->parent())
  {
    // HACK due to coarse collision object let it be
    // scene.disallow_collision_before_retreat.emplace_back(
    //     target_object_name,
    //     target_object->parent()->id());
  }

  return scene;
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
