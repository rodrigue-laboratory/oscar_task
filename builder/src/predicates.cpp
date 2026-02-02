#include <oscar/task_builder/predicates.h>
#include <moveit/planning_scene/planning_scene.h>

namespace oscar {
namespace task_builder {
namespace predicate {

/// Object name is a robot link or an attached collision object
moveit::task_constructor::stages::PredicateFilter::Predicate objectIsAttachedToRobot(const std::string& object_name)
{
  return [object_name](const moveit::task_constructor::SolutionBase& s, std::string& comment) {
    std::string delimiter = "/";
    std::string object_token = object_name.substr(0, object_name.find(delimiter));

    // Object is a robot link
    if (s.start()->scene()->getCurrentState().getLinkModel(object_token))
      return true;

    // Object is an attached collision object
    if (s.start()->scene()->getCurrentState().hasAttachedBody(object_token))
      return true;

    char msg[100];
    snprintf(msg, sizeof(msg), "'%s' object must be either a robot link or an attached collision object",
             object_name.c_str());

    comment = msg;
    return false;
  };
}

}  // namespace predicate
}  // namespace task_builder
}  // namespace oscar
