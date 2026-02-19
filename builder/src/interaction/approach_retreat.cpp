#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/motion/approach_retreat.h>

#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <oscar/task_builder/robot/passthrough_controllers.h>

namespace oscar {
namespace task_builder {
namespace interaction {

// ============================================================
// Helpers
// ============================================================

static moveit::task_constructor::Stage::pointer makeAllowCollision(const std::string& name, const NamePairs& pairs,
                                                                   bool allow)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(name);

  for (const auto& p : pairs)
    stage->allowCollisions(p.first, p.second, allow);

  return stage;
}

static moveit::task_constructor::Stage::pointer makeAttach(const std::string& name, const NamePairs& pairs)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(name);

  for (const auto& p : pairs)
    stage->attachObject(p.first, p.second);

  return stage;
}

static moveit::task_constructor::Stage::pointer makeDetach(const std::string& name, const NamePairs& pairs)
{
  auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(name);

  for (const auto& p : pairs)
    stage->detachObject(p.first, p.second);

  return stage;
}

// ============================================================
// BUILD
// ============================================================

void ApproachRetreat::build(moveit::task_constructor::ContainerBase& container,
                            moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                            const FrameSpec& source, const FrameSpec& target, const MotionConfig& motion_config,
                            const SceneConfig& scene_config, moveit::task_constructor::Stage::pointer action_stage)

{
  // ------------------------------------------------------------
  // Serial container for clean ordering
  // ------------------------------------------------------------

  auto serial = std::make_unique<moveit::task_constructor::SerialContainer>("approach_retreat");

  container.properties().exposeTo(serial->properties(), { "group", "eef" });
  serial->properties().configureInitFrom(moveit::task_constructor::Stage::PARENT);

  //////////////////////////////////////////////////
  motion::StageCallbacks callbacks;

  // ============================================================
  // Pre-approach
  // ============================================================

  callbacks.pre_approach = std::make_unique<StageWrapper>();
  callbacks.pre_approach->insertCallback(passthrough_controllers::executeTrajectory(ctx.planning_group));

  // Disallow collision (Backward Propagation -> allow = true)
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (pre-approach)");

    for (const auto& pair : scene_config.disallow_collision_before_retreat)
      stage->allowCollisions(pair.first, pair.second, true);

    callbacks.pre_approach->insertStageAfter(std::move(stage));
  }

  // ============================================================
  // Approach
  // ============================================================

  callbacks.approach = std::make_unique<StageWrapper>();

  // Allow collision (Backward Propagation -> allow = false)
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (approach)");

    for (const auto& pair : scene_config.allow_collision_before_approach)
      stage->allowCollisions(pair.first, pair.second, false);

    callbacks.approach->insertStageAfter(std::move(stage));
  }

  // ============================================================
  // Pre-retreat
  // ============================================================

  callbacks.pre_retreat = std::make_unique<StageWrapper>();

  // Allow collision (Forward Propagation)
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (pre-retreat)");

    for (const auto& pair : scene_config.allow_collision_before_approach)
      stage->allowCollisions(pair.first, pair.second, true);

    callbacks.pre_retreat->insertStageBefore(std::move(stage));
  }

  // Detach objects
  if (!scene_config.detach_after_approach.empty())
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("detach object");

    for (const auto& pair : scene_config.detach_after_approach)
      stage->detachObject(pair.object, pair.link);

    callbacks.pre_retreat->insertStageBefore(std::move(stage));
  }

  // Remove objects
  if (!scene_config.detach_after_approach.empty())
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("remove object");

    for (const auto& obj : scene_config.remove_after_approach)
      stage->removeObject(obj);

    callbacks.pre_retreat->insertStageBefore(std::move(stage));
  }

  // Attach objects
  if (!scene_config.attach_after_approach.empty())
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("attach object");

    for (const auto& pair : scene_config.attach_after_approach)
      stage->attachObject(pair.object, pair.link);

    callbacks.pre_retreat->insertStageBefore(std::move(stage));
  }

  // Disallow collision (Forward Propagation)
  {
    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (retreat)");

    for (const auto& pair : scene_config.disallow_collision_before_retreat)
      stage->allowCollisions(pair.first, pair.second, false);

    callbacks.pre_retreat->insertStageAfter(std::move(stage));
  }

  // ============================================================
  // Retreat
  // ============================================================

  callbacks.retreat = std::make_unique<StageWrapper>();
  callbacks.retreat->insertCallback(passthrough_controllers::executeTrajectory(ctx.planning_group));

  // ============================================================
  // Contact injection
  // ============================================================

  // if (config.contact_mode == ContactMode::FORCE)
  // {
  //   if (!ctx.contact_strategy)
  //     throw std::runtime_error("Insert requires contact but no ContactControlStrategy available");

  //   if (!config.contact)
  //     throw std::runtime_error("Insert FORCE mode requires ContactConfig");

  //   ctx.contact_strategy->wrapApproach(callbacks.approach.get(), *config.contact);

  //   ctx.contact_strategy->wrapRetreat(callbacks.pre_retreat.get(), *config.contact);
  // }
  // else
  // {
  //   // pure position control
  //   callbacks.approach->insertCallback(passthrough_controllers::executeTrajectory(ctx.planning_group));

  //   callbacks.pre_retreat->insertCallback(passthrough_controllers::executeTrajectory(ctx.planning_group));
  // }

  // ============================================================
  // Planning Context
  // ============================================================

  // ============================================================
  // Delegate to Motion Layer
  // ============================================================

  motion::ApproachRetreat motion_layer;

  motion_layer.build(*serial, monitoring_stage, ctx, source, target, motion_config.approach, motion_config.retreat,
                     std::move(action_stage), std::move(callbacks));

  //////////////////////////////////////////////////

  container.add(std::move(serial));
}

}  // namespace interaction
}  // namespace task_builder
}  // namespace oscar
