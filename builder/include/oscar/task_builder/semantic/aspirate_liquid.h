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

class AspirateLiquid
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
    // Liquid parameters
    // ----------------------------------------------------------

    double distance_below_liquid = 0.001;

    double volume = 0.0;
    double speed = 0.01;
    std::size_t mix_cycles = 0;

    bool allow_contact = true;

    // ----------------------------------------------------------
    // Default constructor
    // ----------------------------------------------------------

    Config()
    {
      // Motion defaults
      auto& approach = motion.approach;

      approach.pre_approach.mode = motion::DistanceSampling::Mode::UNIFORM;
      approach.pre_approach.min = 0.005;
      approach.pre_approach.max = 0.3;
      approach.pre_approach.max_samples = 5;

      approach.approach_distance = 0.005;
      approach.insertion.angle_delta = M_PI_2;
      approach.ik.max_solutions = 1;

      auto& retreat = motion.retreat;

      retreat.pre_retreat_distance = 0.005;

      retreat.retreat.mode = motion::DistanceSampling::Mode::UNIFORM;
      retreat.retreat.min = 0.005;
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
