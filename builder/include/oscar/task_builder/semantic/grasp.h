#pragma once

#include <memory>
#include <string>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stage.h>

#include <oscar/task_builder/context/task_context.h>
#include <oscar/task_builder/motion/approach_retreat.h>

#include <sodf/object.h>

namespace oscar {
namespace task_builder {
namespace semantic {

class Grasp
{
public:
  /**
   * @brief Build a grasp operation using the generic ApproachRetreat interaction layer.
   *
   * This is the semantic layer:
   *  - Resolves SODF frames
   *  - Defines attachment logic
   *  - Defines collision rules
   *  - Defines motion sampling parameters
   *
   * The interaction layer handles:
   *  - Allow/disallow collision stages
   *  - Attach/detach stages
   *  - Bidirectional MTC propagation
   */
  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& ctx,
                    sodf::ObjectMap& object_map, const motion::FrameSpec& source, const motion::FrameSpec& target);
};

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
