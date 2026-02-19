
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stage.h>

#include <oscar/task_builder/motion/approach_retreat.h>
#include <oscar/task_builder/context/task_context.h>
#include <oscar/task_builder/stage_wrapper.h>

namespace oscar {
namespace task_builder {
namespace interaction {

// ============================================================
// Collision Pair
// ============================================================

using NamePair = std::pair<std::string, std::string>;
using NamePairs = std::vector<NamePair>;

// ============================================================
// Attachment Specification
// ============================================================

struct AttachmentSpec
{
  std::string object;
  std::string link;

  AttachmentSpec() = default;

  AttachmentSpec(std::string obj, std::string lnk) : object(std::move(obj)), link(std::move(lnk))
  {
  }
};

// ============================================================
// Interaction-Level Configuration
// ============================================================

// ============================================================
// Generic Interaction Primitive
// ============================================================

class ApproachRetreat
{
public:
  struct MotionConfig
  {
    motion::Approach::Config approach;
    motion::Retreat::Config retreat;
  };

  struct SceneConfig
  {
    NamePairs allow_collision_before_approach;
    NamePairs disallow_collision_before_retreat;

    std::vector<AttachmentSpec> attach_after_approach;
    std::vector<AttachmentSpec> detach_after_approach;

    std::vector<std::string> remove_after_approach;
  };

  /**
   * @brief Build full interaction-level approach/retreat block
   *
   * Structure:
   *
   *   SerialContainer
   *       allow collision (optional)
   *       pre-approach sampling
   *       approach
   *       attach objects (optional, multiple)
   *       pre-retreat
   *       retreat
   *       detach objects (optional, multiple)
   *       disallow collision (optional)
   *       post stage (optional)
   *
   */
  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx, const FrameSpec& source,
                    const FrameSpec& target, const MotionConfig& motion_config, const SceneConfig& scene_config,
                    moveit::task_constructor::Stage::pointer action_stage = nullptr);
};

}  // namespace interaction
}  // namespace task_builder
}  // namespace oscar
