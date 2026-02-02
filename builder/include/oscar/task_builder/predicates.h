#pragma once

#include <moveit/task_constructor/stages/predicate_filter.h>

namespace oscar {
namespace task_builder {
namespace predicate {

/// Object name is a robot link or an attached collision object
moveit::task_constructor::stages::PredicateFilter::Predicate objectIsAttachedToRobot(const std::string& object_name);

}  // namespace predicate
}  // namespace task_builder
}  // namespace oscar
