#include <oscar/task_builder/sodf/sodf_to_moveit.h>

#include <geometric_shapes/mesh_operations.h>
#include <geometric_shapes/shape_operations.h>

#include <sodf/elements/mesh.h>

#include <kdl_conversions/kdl_msg.h>

namespace oscar {
namespace task_builder {

bool sodfToMoveit(const sodf::ObjectPtr object, const sodf::ObjectMap& sodf_map,
                  std::vector<moveit_msgs::CollisionObject>& collision_objects, bool compute_mesh,
                  bool enable_subframes)
{
  // Get this object reference frame
  KDL::Frame ref_frame;

  std::string ref_object_name, ref_element_name;
  sodf::splitObjectElement(object->tf().refFrameId(), ref_object_name, ref_element_name);

  if (!ref_element_name.empty())
  {
    const auto& it = sodf_map.find(ref_object_name);
    if (it == sodf_map.end())
      throw std::runtime_error("Cannot find object reference in map: " + ref_object_name);

    ref_frame = it->second->displayInRoot(ref_element_name);
  }

  KDL::Frame header_frame_to_object = ref_frame * object->tf().frame();

  // optional: compensate for child frame
  if (!object->tf().frameId().empty())
  {
    std::string object_name, element_name;
    sodf::splitObjectElement(object->tf().frameId(), object_name, element_name);

    if (object_name != object->id())
      throw std::runtime_error("frame_id not empty, must be wrt. this object: " + object->id());

    KDL::Frame frame = object->displayInRoot(element_name);

    header_frame_to_object = header_frame_to_object * frame.Inverse();
  }

  geometry_msgs::Pose header_frame_to_object_msg;
  tf::poseKDLToMsg(header_frame_to_object, header_frame_to_object_msg);

  // Mesh
  moveit_msgs::CollisionObject co;
  co.id = object->id();
  co.header.frame_id = ref_object_name;
  co.operation = co.ADD;
  co.pose = header_frame_to_object_msg;

  // co.meshes.resize(object->meshes().size());
  // co.mesh_poses.resize(object->meshes().size());

  auto scaling = Eigen::Vector3d(1.0, 1.0, 1.0);
  for (const auto& mesh_id : object->meshes())
  {
    sodf::elements::Mesh* mesh = object->getElement<sodf::elements::Mesh>(mesh_id);
    if (!mesh)
      throw std::runtime_error("Cannot retrieve mesh id:" + mesh_id + "from object " + object->id());

    // mesh
    if (compute_mesh)
    {
      shapes::ShapeMsg shape_msg;

      std::unique_ptr<const shapes::Shape> shape =
          std::unique_ptr<const shapes::Shape>(shapes::createMeshFromResource(mesh->url(), scaling));
      shapes::constructMsgFromShape(shape.get(), shape_msg);
      co.meshes.push_back(boost::get<shape_msgs::Mesh>(shape_msg));
    }
    // mesh pose
    KDL::Frame frame;
    geometry_msgs::Pose pose;

    frame = object->displayInRoot(mesh_id);
    tf::poseKDLToMsg(frame, pose);

    co.mesh_poses.push_back(pose);
  }

  // subframes
  if (enable_subframes)
  {
    const auto& elements = object->getElements();

    for (auto const& [key, val] : elements)
    {
      if (!val)
        continue;
      auto tf = val->getTransform();
      if (!tf)
        continue;

      co.subframe_names.push_back(key);
      co.subframe_poses.emplace_back();

      tf::PoseKDLToMsg(tf->frame(), co.subframe_poses.back());
    }
  }

  collision_objects.push_back(co);

  return true;
}

bool sodfToMoveit(const sodf::ObjectMap& sodf_map, std::vector<moveit_msgs::CollisionObject>& collision_objects,
                  bool compute_mesh, bool enable_subframes)
{
  for (const auto& [key, val] : sodf_map)
  {
    if (!sodfToMoveit(val, sodf_map, collision_objects, compute_mesh, enable_subframes))
      return false;
  }

  return true;
}

}  // namespace task_builder
}  // namespace oscar
