#include <mimik/task_builder/sodf/sodf_to_moveit.h>

#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>

#include <kdl_conversions/kdl_msg.h>

namespace mimik {
namespace task_builder {

bool sodfToMoveit(const std::string& object_id, const sodf::ObjectPtr object, const sodf::ObjectMap& sodf_map,
                  std::vector<moveit_msgs::CollisionObject>& collision_objects)
{
  std::string_view object_sv, element_sv;
  sodf::splitObjectElement(object->tf().refFrameId(), object_sv, element_sv);

  std::cout << "Object object_id = " << object_id << std::endl;
  std::cout << "Split Object = " << object_sv << std::endl;
  std::cout << "Split Element = " << element_sv << std::endl;

  geometry_msgs::Pose pose;

  // wrt. an element
  if (!element_sv.empty())
  {
    const auto& it = sodf_map.find(object_sv);
    if (it == sodf_map.end())
      return false;

    auto element_frame = it->second->displayInRoot(std::string(element_sv));
    KDL::Frame obj_to_element = element_frame * object->tf().frame();

    tf::poseKDLToMsg(obj_to_element, pose);
  }
  // wrt. the object origin
  else
  {
    tf::poseKDLToMsg(object->tf().frame(), pose);
  }

  // Mesh
  shapes::ShapeMsg shape_msg;
  auto scaling = Eigen::Vector3d(1.0, 1.0, 1.0);

  std::unique_ptr<const shapes::Shape> shape =
      std::unique_ptr<const shapes::Shape>(shapes::createMeshFromResource(object->mesh().url(), scaling));
  shapes::constructMsgFromShape(shape.get(), shape_msg);

  moveit_msgs::CollisionObject co;
  co.id = object_id;
  co.header.frame_id = std::string(object_sv);
  co.operation = co.ADD;
  co.meshes.resize(1);
  co.meshes[0] = boost::get<shape_msgs::Mesh>(shape_msg);
  co.mesh_poses.resize(1);
  co.mesh_poses[0] = pose;

  // std::cout << co << std::endl;

  collision_objects.emplace_back(co);

  return true;
}

bool sodfToMoveit(const sodf::ObjectMap& sodf_map, std::vector<moveit_msgs::CollisionObject>& collision_objects)
{
  for (const auto& [key, val] : sodf_map)
  {
    if (!sodfToMoveit(key, val, sodf_map, collision_objects))
      return false;
  }

  return true;
}

}  // namespace task_builder
}  // namespace mimik
