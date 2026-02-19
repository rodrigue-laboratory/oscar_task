#pragma once

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stage.h>

#include <oscar/task_builder/context/task_context.h>
#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/semantic/frame_resolver.h>

#include <sodf/object.h>

namespace oscar {
namespace task_builder {
namespace semantic {

class EjectTip
{
public:
  // ============================================================
  // Config
  // ============================================================

  struct Config
  {
    // ----------------------------------------------------------
    // Motion configuration (delegated to interaction layer)
    // ----------------------------------------------------------

    interaction::ApproachRetreat::MotionConfig motion;

    // ----------------------------------------------------------
    // Semantic tuning
    // ----------------------------------------------------------

    // ----------------------------------------------------------
    // Defaults
    // ----------------------------------------------------------

    Config()
    {
      // -----------------------------
      // Approach defaults
      // -----------------------------

      auto& approach = motion.approach;

      approach.pre_approach.mode = motion::DistanceSampling::Mode::UNIFORM;
      approach.pre_approach.min = 0.005;
      approach.pre_approach.max = 0.3;
      approach.pre_approach.max_samples = 5;

      approach.approach_distance = 0.005;
      approach.insertion.angle_delta = 2 * M_PI;
      approach.ik.max_solutions = 1;

      // -----------------------------
      // Retreat defaults
      // -----------------------------

      auto& retreat = motion.retreat;

      retreat.pre_retreat_distance = 0.01;  // slightly larger than approach

      retreat.retreat.mode = motion::DistanceSampling::Mode::UNIFORM;
      retreat.retreat.min = 0.01;
      retreat.retreat.max = 0.3;
      retreat.retreat.max_samples = 5;
    }
  };

  // ============================================================
  // Build
  // ============================================================

  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                    sodf::ObjectMap& object_map, const FrameSpec& source, const FrameSpec& target,
                    const Config& config = Config());

private:
  // ============================================================
  // Scene builder (semantic policy)
  // ============================================================

  static interaction::ApproachRetreat::SceneConfig buildScene(const TaskContext& ctx, const ResolvedFrame& source,
                                                              const ResolvedFrame& target, const Config& config);
};

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
