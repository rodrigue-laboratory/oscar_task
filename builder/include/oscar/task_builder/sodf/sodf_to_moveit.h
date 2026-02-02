#ifndef SODF_TO_MOVEIT_H_
#define SODF_TO_MOVEIT_H_

#include <moveit_msgs/CollisionObject.h>
#include <sodf/object.h>

namespace oscar {
namespace task_builder {
bool sodfToMoveit(const sodf::ObjectPtr object, const sodf::ObjectMap& sodf_map,
                  std::vector<moveit_msgs::CollisionObject>& collision_objects, bool compute_mesh = true,
                  bool enable_subframes = false);

bool sodfToMoveit(const sodf::ObjectMap& sodf_map, std::vector<moveit_msgs::CollisionObject>& collision_objects,
                  bool compute_mesh = true, bool enable_subframes = false);

}  // namespace task_builder
}  // namespace oscar

#endif  // SODF_TO_MOVEIT_H_
