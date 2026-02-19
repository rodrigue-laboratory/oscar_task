#pragma once

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/stages/connect.h>
#include <moveit/task_constructor/solvers/planner_interface.h>

#include <oscar/task_builder/context/task_context.h>

namespace oscar {
namespace task_builder {
namespace semantic {

/**
 * Resolve monitoring stage safely.
 *
 * If provided is non-null, it is returned.
 * Otherwise, if container is a SerialContainer,
 * the last executable (non-container) child is returned.
 */
inline moveit::task_constructor::Stage* resolveMonitoring(moveit::task_constructor::ContainerBase& container,
                                                          moveit::task_constructor::Stage* provided,
                                                          bool required = true)
{
  using namespace moveit::task_constructor;

  if (provided)
    return provided;

  auto* serial = dynamic_cast<SerialContainer*>(&container);

  if (!serial || serial->numChildren() == 0)
  {
    if (!required)
      return nullptr;

    std::ostringstream oss;
    oss << "[resolveMonitoring] Cannot auto-deduce monitoring stage.\n"
        << "Container: '" << container.name() << "'\n"
        << "Reason: Not a SerialContainer or empty.\n";
    throw std::runtime_error(oss.str());
  }

  // Walk backwards until valid stage is found
  for (int i = static_cast<int>(serial->numChildren()) - 1; i >= 0; --i)
  {
    Stage* candidate = (*serial)[i];

    // 1- Descend into nested containers
    if (auto* child_container = dynamic_cast<ContainerBase*>(candidate))
    {
      // recursively resolve inside child container
      return resolveMonitoring(*child_container, nullptr, required);
    }

    // 2- Skip Connecting stages (Connect, etc.)
    if (dynamic_cast<Connecting*>(candidate))
      continue;

    // 3- Found valid stage
    return candidate;
  }

  if (required)
  {
    std::ostringstream oss;
    oss << "[resolveMonitoring] No suitable monitoring stage found.\n"
        << "Container: '" << container.name() << "'\n"
        << "All children are containers or Connecting stages.\n";
    throw std::runtime_error(oss.str());
  }

  return nullptr;
}

/**
 * Automatically insert a Connect stage if:
 *   - container is SerialContainer
 *   - it already has children
 *   - last child is not already a Connect stage
 *
 * Returns the stage that should be used as monitoring afterwards.
 */
inline void autoInsertConnect(moveit::task_constructor::ContainerBase& container, const TaskContext& ctx)
{
  using namespace moveit::task_constructor;

  auto* serial = dynamic_cast<SerialContainer*>(&container);

  if (!serial || serial->numChildren() == 0)
    return;

  // ------------------------------------------------------------
  // Descend recursively to deepest effective stage
  // ------------------------------------------------------------

  Stage* current = (*serial)[serial->numChildren() - 1];

  while (auto* nested = dynamic_cast<ContainerBase*>(current))
  {
    auto* nested_serial = dynamic_cast<SerialContainer*>(nested);

    if (!nested_serial || nested_serial->numChildren() == 0)
      break;

    current = (*nested_serial)[nested_serial->numChildren() - 1];
  }

  // ------------------------------------------------------------
  // If deepest stage already Connect → do nothing
  // ------------------------------------------------------------

  if (dynamic_cast<stages::Connect*>(current))
    return;

  // ------------------------------------------------------------
  // Determine planner configuration
  // ------------------------------------------------------------

  auto solver = ctx.connect.solver ? ctx.connect.solver : ctx.solver;

  auto group = !ctx.connect.planning_group.empty() ? ctx.connect.planning_group : ctx.planning_group;

  if (!solver)
  {
    std::ostringstream oss;
    oss << "[autoInsertConnect] Cannot insert Connect.\n"
        << "Container: '" << container.name() << "'\n"
        << "Reason: No solver available.\n"
        << "Hint: Provide TaskContext::solver or "
           "TaskContext::connect.solver.";
    throw std::runtime_error(oss.str());
  }

  if (group.empty())
  {
    std::ostringstream oss;
    oss << "[autoInsertConnect] Cannot insert Connect.\n"
        << "Container: '" << container.name() << "'\n"
        << "Reason: planning_group is empty.\n"
        << "Hint: Provide TaskContext::planning_group or "
           "TaskContext::connect.planning_group.";
    throw std::runtime_error(oss.str());
  }

  // ------------------------------------------------------------
  // Insert Connect stage
  // ------------------------------------------------------------

  auto connect = std::make_unique<stages::Connect>("connect", stages::Connect::GroupPlannerVector{ { group, solver } });

  connect->setTimeout(ctx.connect.timeout);
  connect->properties().configureInitFrom(Stage::PARENT);

  serial->add(std::move(connect));
}

}  // namespace semantic
}  // namespace task_builder
}  // namespace oscar
