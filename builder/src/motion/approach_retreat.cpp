#include <oscar/task_builder/motion/approach_retreat.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/generate_insertion_pose.h>
#include <moveit/task_constructor/stages/compute_ik.h>
#include <moveit/task_constructor/stages/noop.h>

#include <eigen_conversions/eigen_msg.h>

using namespace moveit::task_constructor;
using namespace moveit::task_constructor::stages;

namespace oscar {
namespace task_builder {
namespace motion {

namespace {

// ------------------------------------------------------------
// Uniform Sampling
// ------------------------------------------------------------

std::vector<double> generateUniformSamples(double min, double max, int count)
{
  std::vector<double> samples;

  if (count <= 1)
  {
    samples.push_back(min);
    return samples;
  }

  double step = (max - min) / static_cast<double>(count - 1);

  for (int i = 0; i < count; ++i)
    samples.push_back(min + i * step);

  return samples;
}

// ------------------------------------------------------------
// Create MoveRelative
// ------------------------------------------------------------

std::unique_ptr<MoveRelative> makeMoveRelative(const std::string& name, const TaskContext& ctx,
                                               const FrameSpec& ik_frame, const FrameSpec& direction_frame,
                                               const Eigen::Vector3d& axis, double distance)
{
  auto stage = std::make_unique<MoveRelative>(name, ctx.solver);
  stage->setGroup(ctx.planning_group);

  stage->setIKFrame(ik_frame.offset, ik_frame.frame);

  geometry_msgs::Vector3Stamped vec;
  vec.header.frame_id = direction_frame.frame;

  vec.vector.x = axis.x() * distance;
  vec.vector.y = axis.y() * distance;
  vec.vector.z = axis.z() * distance;

  stage->setDirection(vec);
  stage->setDirectionOffset(direction_frame.offset);

  return stage;
}

}  // namespace

// ============================================================
// APPROACH
// ============================================================

void Approach::build(ContainerBase& container, Stage* monitoring_stage, const TaskContext& ctx, const FrameSpec& source,
                     const FrameSpec& target, const Config& config, StageWrapper::pointer pre,
                     StageWrapper::pointer main)
{
  // ----------------------------------------------------------
  // PRE-APPROACH (sampling)
  // ----------------------------------------------------------

  if (config.pre_approach.enabled())
  {
    auto parallel = std::make_unique<Alternatives>("pre-approach sampling");

    auto samples =
        generateUniformSamples(config.pre_approach.min, config.pre_approach.max, config.pre_approach.max_samples);

    for (double d : samples)
    {
      auto stage = makeMoveRelative("pre-approach", ctx, source, target, Eigen::Vector3d::UnitX(), d);

      parallel->insert(std::move(stage));
    }

    if (pre)
      pre->wrapStage(container, std::move(parallel));
    else
      container.insert(std::move(parallel));
  }

  // ----------------------------------------------------------
  // MAIN APPROACH
  // ----------------------------------------------------------

  if (config.approach_distance > 0.0)
  {
    auto stage = makeMoveRelative("approach", ctx, source, target, Eigen::Vector3d::UnitX(), config.approach_distance);

    if (main)
      main->wrapStage(container, std::move(stage));
    else
      container.insert(std::move(stage));
  }

  // ----------------------------------------------------------
  // IK + Insertion Pose
  // ----------------------------------------------------------

  auto generate = std::make_unique<GenerateInsertionPose>("generate insertion pose");
  generate->properties().configureInitFrom(Stage::PARENT);
  generate->setObject(target.frame);
  generate->setObjectOffset(target.offset);
  generate->setAngleDelta(config.insertion.angle_delta);
  generate->setRotationAxis(Eigen::Vector3d::UnitX());
  generate->setMonitoredStage(monitoring_stage);

  auto compute = std::make_unique<ComputeIK>("pose IK", std::move(generate));
  compute->setMaxIKSolutions(config.ik.max_solutions);
  compute->setMinSolutionDistance(config.ik.min_solution_distance);
  compute->setIgnoreCollisions(config.ik.ignore_collisions);
  compute->setIKFrame(source.offset, source.frame);
  compute->setIgnoreCollisions(true);

  compute->properties().configureInitFrom(Stage::PARENT, { "group", "eef" });
  compute->properties().configureInitFrom(Stage::INTERFACE, { "target_pose" });

  container.insert(std::move(compute));
}

// ============================================================
// RETREAT
// ============================================================

void Retreat::build(ContainerBase& container, const TaskContext& ctx, const FrameSpec& source, const FrameSpec& target,
                    const Config& config, StageWrapper::pointer pre, StageWrapper::pointer main)
{
  // ----------------------------------------------------------
  // PRE-RETREAT
  // ----------------------------------------------------------

  if (config.pre_retreat_distance > 0.0)
  {
    auto stage =
        makeMoveRelative("pre-retreat", ctx, source, target, -Eigen::Vector3d::UnitX(), config.pre_retreat_distance);

    if (pre)
      pre->wrapStage(container, std::move(stage));
    else
      container.insert(std::move(stage));
  }

  // ----------------------------------------------------------
  // RETREAT SAMPLING
  // ----------------------------------------------------------

  if (config.retreat.enabled())
  {
    auto parallel = std::make_unique<Alternatives>("retreat sampling");

    auto samples = generateUniformSamples(config.retreat.min, config.retreat.max, config.retreat.max_samples);

    for (double d : samples)
    {
      auto stage = makeMoveRelative("retreat", ctx, source, target, -Eigen::Vector3d::UnitX(), d);

      parallel->insert(std::move(stage));
    }

    if (main)
      main->wrapStage(container, std::move(parallel));
    else
      container.insert(std::move(parallel));
  }

  // ----------------------------------------------------------
  // RETREAT BARRIER (Needed to auto-deduce the monitoring stage)
  // ----------------------------------------------------------
  if (config.retreat.enabled())
  {
    auto noop = std::make_unique<stages::NoOp>("retreat barrier");
    container.insert(std::move(noop));
  }
}

// ============================================================
// APPROACH + RETREAT
// ============================================================

void ApproachRetreat::build(ContainerBase& container, Stage* monitoring_stage, const TaskContext& ctx,
                            const FrameSpec& source, const FrameSpec& target, const Approach::Config& approach_config,
                            const Retreat::Config& retreat_config, Stage::pointer action_stage,
                            StageCallbacks callbacks)

{
  // Approach
  Approach::build(container, monitoring_stage, ctx, source, target, approach_config, std::move(callbacks.pre_approach),
                  std::move(callbacks.approach));

  // Optional action
  if (action_stage)
    container.insert(std::move(action_stage));

  // Retreat
  Retreat::build(container, ctx, source, target, retreat_config, std::move(callbacks.pre_retreat),
                 std::move(callbacks.retreat));
}

}  // namespace motion
}  // namespace task_builder
}  // namespace oscar
