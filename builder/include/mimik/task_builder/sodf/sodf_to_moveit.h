#ifndef SODF_TO_MOVEIT_H_
#define SODF_TO_MOVEIT_H_

#include <moveit_msgs/CollisionObject.h>
#include <sodf/object.h>

namespace mimik {
namespace task_builder {
bool sodfToMoveit(const std::string& object_id, const sodf::ObjectPtr object, const sodf::ObjectMap& sodf_map,
                  std::vector<moveit_msgs::CollisionObject>& collision_objects);

bool sodfToMoveit(const sodf::ObjectMap& sodf_map, std::vector<moveit_msgs::CollisionObject>& collision_objects);

}  // namespace task_builder
}  // namespace mimik

#endif  // SODF_TO_MOVEIT_H_
