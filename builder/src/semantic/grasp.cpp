#include <oscar/task_builder/semantic/grasp.h>
#include <oscar/task_builder/interaction/approach_retreat.h>
#include <oscar/task_builder/motion/approach_retreat.h>
#include <oscar/task_builder/definitions.h>
#include <cmath>

namespace oscar {
namespace task_builder {
namespace semantic {

void Grasp::build(moveit::task_constructor::ContainerBase& container, moveit::task_constructor::Stage* monitoring_stage,
                  const TaskContext& ctx, sodf::ObjectMap& object_map, const motion::FrameSpec& source,
                  const motion::FrameSpec& target)
{
  container.setProperty("group", ctx.planning_group);
  container.setProperty("eef", ctx.end_effector);

  // ------------------------------------------------------------
  // 1️⃣ Resolve SODF objects
  // ------------------------------------------------------------

  std::string source_object_name, source_element_name;
  sodf::splitObjectElement(source.frame, source_object_name, source_element_name);

  std::string target_object_name, target_element_name;
  sodf::splitObjectElement(target.frame, target_object_name, target_element_name);

  auto source_it = object_map.find(source_object_name);
  auto target_it = object_map.find(target_object_name);

  std::shared_ptr<sodf::Object> source_object = (source_it != object_map.end()) ? source_it->second : nullptr;

  std::shared_ptr<sodf::Object> target_object = (target_it != object_map.end()) ? target_it->second : nullptr;

  if (!target_object)
    throw std::runtime_error("Grasp: target object not found: " + target_object_name);

  // ------------------------------------------------------------
  // 2️⃣ Compute offsets
  // ------------------------------------------------------------

  Eigen::Isometry3d source_offset = source.offset;
  Eigen::Isometry3d target_offset = target.offset;

  if (source_object && !source_element_name.empty())
    source_offset = source_object->displayInRootEigen(source_element_name) * source.offset;

  if (target_object && !target_element_name.empty())
    target_offset = target_object->displayInRootEigen(target_element_name) * target.offset;

  motion::FrameSpec source_frame{ source_object_name, source_offset };
  motion::FrameSpec target_frame{ target_object_name, target_offset };

  // ------------------------------------------------------------
  // 3️⃣ Build Interaction Config
  // ------------------------------------------------------------

  interaction::InteractionApproachRetreatConfig config;

  std::vector<std::string> eef_touch_links{ "robotiq_2f140_left_fingertip_pad", "robotiq_2f140_right_fingertip_pad" };

  // -----------------------------
  // Allow collision BEFORE approach
  // -----------------------------

  if (target_object->parent())
  {
    config.allow_collision_before_approach.emplace_back(target_object->parent()->id(), target_object_name);
  }

  for (const auto& link : eef_touch_links)
  {
    config.allow_collision_before_approach.emplace_back(link, target_object_name);
  }

  // -----------------------------
  // Attach AFTER approach
  // -----------------------------

  config.attach_after_approach.emplace_back(target_object_name, source_object_name);

  // Attach children automatically
  for (const auto& child : target_object->children())
  {
    config.attach_after_approach.emplace_back(child->id(), source_object_name);
  }

  // -----------------------------
  // Disallow AFTER retreat
  // -----------------------------

  if (target_object->parent())
  {
    config.disallow_collision_before_retreat.emplace_back(target_object->parent()->id(), target_object_name);
  }

  for (const auto& link : eef_touch_links)
  {
    config.disallow_collision_before_retreat.emplace_back(link, target_object_name);
  }

  // ------------------------------------------------------------
  // 4️⃣ Motion parameters
  // ------------------------------------------------------------

  auto& approach = config.approach;

  approach.pre_approach.mode = motion::DistanceSampling::Mode::UNIFORM;
  approach.pre_approach.min = 0.01;
  approach.pre_approach.max = 0.2;
  approach.pre_approach.max_samples = 8;

  approach.approach_distance = 0.01;
  approach.insertion.angle_delta = M_PI;
  approach.ik.max_solutions = 2;

  auto& retreat = config.retreat;

  retreat.pre_retreat_distance = 0.01;
  retreat.retreat.mode = motion::DistanceSampling::Mode::UNIFORM;
  retreat.retreat.min = 0.01;
  retreat.retreat.max = 0.2;
  retreat.retreat.max_samples = 8;

  // ------------------------------------------------------------
  // 5️⃣ Call interaction layer
  // ------------------------------------------------------------

  interaction::ApproachRetreat interaction_layer;

  interaction_layer.build(container, monitoring_stage, ctx, source_frame, target_frame, config);
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
