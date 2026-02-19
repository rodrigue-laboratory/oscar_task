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

/**
 * @brief Semantic action: Insert a disposable tip into a pipette.
 *
 * This represents a meaningful robotic action.
 * It configures motion and contact behavior and delegates to interaction layer.
 *
 * No controller-specific logic should appear here.
 */

class InsertTip
{
public:
  struct Config
  {
    interaction::ApproachRetreat::MotionConfig motion;
    // additional semantic-level tuning here
    Config()
    {
      // -----------------------------
      // Approach defaults
      // -----------------------------
      auto& approach = motion.approach;

      approach.pre_approach.mode = motion::DistanceSampling::Mode::UNIFORM;
      approach.pre_approach.min = 0.01;
      approach.pre_approach.max = 0.3;
      approach.pre_approach.max_samples = 10;

      approach.approach_distance = 0.006;
      approach.insertion.angle_delta = M_PI_2;
      approach.ik.max_solutions = 2;

      // -----------------------------
      // Retreat defaults
      // -----------------------------
      auto& retreat = motion.retreat;

      retreat.pre_retreat_distance = 0.006;

      retreat.retreat.mode = motion::DistanceSampling::Mode::UNIFORM;
      retreat.retreat.min = 0.006;
      retreat.retreat.max = 0.3;
      retreat.retreat.max_samples = 10;
    }
  };

  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                    sodf::ObjectMap& object_map, const FrameSpec& source, const FrameSpec& target,
                    const Config& config = Config());

private:
  static interaction::ApproachRetreat::SceneConfig
  buildScene(const TaskContext& ctx, const semantic::ResolvedFrame& source, const semantic::ResolvedFrame& target);
};

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
