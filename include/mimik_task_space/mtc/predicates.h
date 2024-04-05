#ifndef PREDICATES_H_
#define PREDICATES_H_

#include <moveit/task_constructor/stages/predicate_filter.h>

namespace mtc {

/// Object name is a robot link or an attached collision object
moveit::task_constructor::stages::PredicateFilter::Predicate objectIsAttachedToRobot(const std::string& object_name);

}  // namespace mtc

#endif  // PREDICATES_H_
