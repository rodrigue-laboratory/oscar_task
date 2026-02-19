#pragma once

#include <memory>
#include <string>

#include <Eigen/Geometry>

#include <sodf/object.h>

#include <oscar/task_builder/motion/approach_retreat.h>

namespace oscar::task_builder::semantic {

// ============================================================
// ResolvedFrame
// ============================================================

inline Eigen::Isometry3d computeWorldTransform(const std::shared_ptr<sodf::Object>& object)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();

  std::shared_ptr<sodf::Object> current = object;

  while (current)
  {
    const KDL::Frame& f = current->tf().frame();

    Eigen::Isometry3d T_local = Eigen::Isometry3d::Identity();

    T_local.linear() << f.M(0, 0), f.M(0, 1), f.M(0, 2), f.M(1, 0), f.M(1, 1), f.M(1, 2), f.M(2, 0), f.M(2, 1),
        f.M(2, 2);

    T_local.translation() << f.p.x(), f.p.y(), f.p.z();

    T = T_local * T;

    current = current->parent();  // walk up hierarchy
  }

  return T;
}

/**
 * @brief Result of resolving a semantic frame specification.
 *
 * A frame may refer to:
 *   - A SODF object
 *   - A SODF object element (object::element)
 *   - A pure MoveIt link
 *
 * This struct preserves full semantic context.
 */
struct ResolvedFrame
{
  FrameSpec frame;  // Final frame used for motion layer

  std::shared_ptr<sodf::Object> object;  // nullptr if not a SODF object
  std::string object_name;               // Always filled
  std::string element_name;              // Empty if none

  bool isSodf() const
  {
    return object != nullptr;
  }
  bool hasElement() const
  {
    return !element_name.empty();
  }
};

inline ResolvedFrame resolveSourceFrame(const FrameSpec& input, const sodf::ObjectMap& object_map,
                                        const std::string& robot_link)
{
  std::string object_name;
  std::string element_name;

  sodf::splitObjectElement(input.frame, object_name, element_name);

  auto it = object_map.find(object_name);
  if (it == object_map.end())
    throw std::runtime_error("resolveSourceFrame: source must be SODF object.");

  auto object = it->second;

  // ----------------------------------------------------------
  // world → objectRoot
  // ----------------------------------------------------------
  Eigen::Isometry3d T_world_object = computeWorldTransform(object);

  // ----------------------------------------------------------
  // objectRoot → element (local FK)
  // ----------------------------------------------------------
  Eigen::Isometry3d T_object_element = Eigen::Isometry3d::Identity();

  if (!element_name.empty())
    T_object_element = object->displayInRootEigen(element_name);

  // ----------------------------------------------------------
  // world → element
  // ----------------------------------------------------------
  Eigen::Isometry3d T_world_element = T_world_object * T_object_element * input.offset;

  // ----------------------------------------------------------
  // world → robot_link
  // ----------------------------------------------------------
  auto link_it = object_map.find(robot_link);
  if (link_it == object_map.end())
    throw std::runtime_error("resolveSourceFrame: robot_link not found.");

  Eigen::Isometry3d T_world_link = computeWorldTransform(link_it->second);

  // ----------------------------------------------------------
  // link → element
  // ----------------------------------------------------------
  Eigen::Isometry3d T_link_element = T_world_link.inverse() * T_world_element;

  return { FrameSpec{ robot_link, T_link_element }, object, object_name, element_name };
}

inline ResolvedFrame resolveTargetFrame(const FrameSpec& input, const sodf::ObjectMap& object_map)
{
  std::string object_name;
  std::string element_name;

  sodf::splitObjectElement(input.frame, object_name, element_name);

  auto it = object_map.find(object_name);

  // ----------------------------------------------------------
  // Case 1️⃣ SODF object
  // ----------------------------------------------------------
  if (it != object_map.end())
  {
    auto object = it->second;

    Eigen::Isometry3d T_root_element = input.offset;

    if (!element_name.empty())
      T_root_element = object->displayInRootEigen(element_name) * input.offset;

    return { FrameSpec{ object_name, T_root_element }, object, object_name, element_name };
  }

  // ----------------------------------------------------------
  // Case 2️⃣ Pure MoveIt link
  // ----------------------------------------------------------
  return { input, nullptr, object_name, "" };
}

inline void printResolvedFrame(const std::string& label, const semantic::ResolvedFrame& rf)
{
  std::cout << "------------------------------\n";
  std::cout << label << "\n";
  std::cout << "  frame name: " << rf.frame.frame << "\n";
  std::cout << "  object_name: " << rf.object_name << "\n";
  std::cout << "  element: " << rf.element_name << "\n";
  std::cout << "  isSodf: " << rf.isSodf() << "\n";

  const auto& T = rf.frame.offset;

  Eigen::Vector3d t = T.translation();
  Eigen::Vector3d rpy = T.rotation().eulerAngles(0, 1, 2);

  std::cout << "  translation: " << t.x() << ", " << t.y() << ", " << t.z() << "\n";

  std::cout << "  rpy (rad): " << rpy.x() << ", " << rpy.y() << ", " << rpy.z() << "\n";

  std::cout << "------------------------------\n";
}

inline void updateChildTransformForAttachment(const std::shared_ptr<sodf::Object>& parent,
                                              const std::shared_ptr<sodf::Object>& child, const std::string& element_id,
                                              const Eigen::Isometry3d& T_link_element)
{
  if (!parent)
    throw std::runtime_error("Attachment: parent is null.");

  if (!child)
    throw std::runtime_error("Attachment: child is null.");

  std::cout << "ATTACH element_id = " << element_id << std::endl;

  if (element_id.empty())
    throw std::runtime_error("Attachment: target must specify element frame.");

  std::cout << "T_link_element translation = " << T_link_element.translation().transpose() << std::endl;

  // ----------------------------------------------------------
  // 1️⃣ objectRoot → element (local FK)
  // ----------------------------------------------------------

  auto* elem = child->getElement<sodf::Element>(element_id);
  if (!elem)
    throw std::runtime_error("Attachment: element '" + element_id + "' not found in object '" + child->id() + "'");

  const KDL::Frame& f = elem->getTransform()->frame();

  Eigen::Isometry3d T_objectRoot_element = Eigen::Isometry3d::Identity();

  T_objectRoot_element.linear() << f.M(0, 0), f.M(0, 1), f.M(0, 2), f.M(1, 0), f.M(1, 1), f.M(1, 2), f.M(2, 0),
      f.M(2, 1), f.M(2, 2);

  T_objectRoot_element.translation() << f.p.x(), f.p.y(), f.p.z();

  std::cout << "T_objectRoot_element translation = " << T_objectRoot_element.translation().transpose() << std::endl;

  // ----------------------------------------------------------
  // 2️⃣ element → objectRoot
  // ----------------------------------------------------------

  Eigen::Isometry3d T_element_objectRoot = T_objectRoot_element.inverse();

  // ----------------------------------------------------------
  // 3️⃣ link → objectRoot
  // ----------------------------------------------------------

  Eigen::Isometry3d T_link_objectRoot = T_link_element * T_element_objectRoot;

  std::cout << "T_link_objectRoot translation = " << T_link_objectRoot.translation().transpose() << std::endl;

  // ----------------------------------------------------------
  // 4️⃣ Update transform (relative to parent)
  // ----------------------------------------------------------

  child->setTransform(sodf::geometry::Transform(T_link_objectRoot, parent->id(), child->id()));
}

}  // namespace oscar::task_builder::semantic
