#pragma once

#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stage.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

#include <oscar/task_builder/stage_wrapper.h>
#include <oscar/task_builder/frame_spec.h>
#include <oscar/task_builder/context/task_context.h>

namespace oscar {
namespace task_builder {
namespace motion {

// ============================================================
// IK Config
// ============================================================

struct IKConfig
{
  uint32_t max_solutions = 1;
  double min_solution_distance = 1.0;
  bool ignore_collisions = false;
};

// ============================================================
// Sampling
// ============================================================

struct DistanceSampling
{
  enum class Mode
  {
    NONE,
    UNIFORM,
    ADAPTIVE
  };

  Mode mode = Mode::NONE;
  double min = 0.0;
  double max = 0.0;
  int max_samples = 1;

  bool enabled() const
  {
    return mode != Mode::NONE && max_samples > 0 && max > min;
  }
};

// ============================================================
// Insert
// ============================================================

struct InsertionSampling
{
  double angle_delta = 0.0;
};

// ============================================================
// Approach
// ============================================================

class Approach
{
public:
  struct Config
  {
    IKConfig ik;
    InsertionSampling insertion;
    DistanceSampling pre_approach;
    double approach_distance = 0.0;
  };

  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& planning,
                    const FrameSpec& source, const FrameSpec& target, const Config& config,
                    StageWrapper::pointer pre = nullptr, StageWrapper::pointer main = nullptr);
};

// ============================================================
// Retreat
// ============================================================

class Retreat
{
public:
  struct Config
  {
    double pre_retreat_distance = 0.0;
    DistanceSampling retreat;
  };

  static void build(moveit::task_constructor::ContainerBase& container, const TaskContext& planning,
                    const FrameSpec& source, const FrameSpec& target, const Config& config,
                    StageWrapper::pointer pre = nullptr, StageWrapper::pointer main = nullptr);
};

// ============================================================
// Combined callbacks
// ============================================================

struct StageCallbacks
{
  StageWrapper::pointer pre_approach;
  StageWrapper::pointer approach;
  StageWrapper::pointer pre_retreat;
  StageWrapper::pointer retreat;
};

// ============================================================
// Approach + Retreat
// ============================================================

class ApproachRetreat
{
public:
  static void build(moveit::task_constructor::ContainerBase& container,
                    moveit::task_constructor::Stage* monitoring_stage, const TaskContext& planning,
                    const FrameSpec& source, const FrameSpec& target, const Approach::Config& approach_config,
                    const Retreat::Config& retreat_config,
                    moveit::task_constructor::Stage::pointer action_stage = nullptr, StageCallbacks callbacks = {});
};

}  // namespace motion
}  // namespace task_builder
}  // namespace oscar
