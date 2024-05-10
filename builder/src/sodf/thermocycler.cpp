#include <mimik/task_builder/sodf/thermocycler.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/joint.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                             ThermocyclerState state)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh/base", "root");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/base_1k_4.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/base", std::move(element)))
      return nullptr;
  }

  // Element -> PassiveJoint
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI);
    frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);

    auto tf = geometry::Transform(frame, "joint/lid", "root");
    auto joint = KDL::Joint(KDL::Joint::RotY);
    std::map<std::string, double> position_map{
      { "close", 0.0 }, { "open", -M_PI_2 - 0.174533 },  // -100 degrees
    };

    auto element = std::make_unique<elements::PassiveJoint>(tf, joint, position_map);

    if (!object->addElement("joint/lid", std::move(element)))
      return nullptr;
  }

  // Element -> Mesh
  {
    auto joint = object->getElement<elements::PassiveJoint>("joint/lid");
    if (!joint)
      return nullptr;

    KDL::Frame frame = joint->tf().frame().Inverse();
    // frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI_2);
    // frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);
    // frame = frame.Inverse();

    auto tf = geometry::Transform(frame, "mesh/lid", "joint/lid");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/lid_25k.stl";
    // std::string url = "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/bb12.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/lid", std::move(element)))
      return nullptr;
  }

  // Element -> PassiveJoint
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    frame.p = KDL::Vector(0.08556154884, 0.0, -0.0015419616);

    auto tf = geometry::Transform(frame, "joint/handle", "joint/lid");
    auto joint = KDL::Joint(KDL::Joint::RotY);
    std::map<std::string, double> position_map{
      { "close", 0.0 },
      { "open", -M_PI_4 },
    };

    auto element = std::make_unique<elements::PassiveJoint>(tf, joint, position_map);

    if (!object->addElement("joint/handle", std::move(element)))
      return nullptr;
  }

  // Element -> Mesh
  {
    auto joint_lid = object->getElement<elements::PassiveJoint>("joint/lid");
    if (!joint_lid)
      return nullptr;
    auto joint_handle = object->getElement<elements::PassiveJoint>("joint/handle");
    if (!joint_handle)
      return nullptr;

    KDL::Frame mesh_origin;
    // mesh_origin.M = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    // mesh_origin.p = KDL::Vector(0.08455783108, 0.0, 0.21113268516);

    KDL::Frame frame = joint_handle->tf().frame().Inverse() * joint_lid->tf().frame().Inverse() * mesh_origin;
    // frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI_2);
    // frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);
    // frame = frame.Inverse();

    auto tf = geometry::Transform(frame, "mesh/handle", "joint/handle");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/handle_22k.stl";
    // std::string url = "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/bb12.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/handle", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.08436, 0.0, 0.16794261249);

    auto tf = geometry::Transform(frame, "insert/pcr/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement("insert/pcr/from", std::move(element)))
      return nullptr;
  }

  // Element -> Touchscreen
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::Quaternion(0, 0.4146932, 0, 0.9099613);
    frame.p = KDL::Vector(-0.10357994592, 0, 0.1385657087);

    auto tf = geometry::Transform(frame, "touchscreen/center", "root");

    auto element = std::make_unique<elements::Touchscreen>(tf, 0.1178, 0.089);

    if (!object->addElement("touchscreen/center", std::move(element)))
      return nullptr;
  }

  // UI Buttons wrt. the touchscreen center
  {
  }

  object->init();

  if (state == ThermocyclerState::OPEN)
  {
    object->updateJointPosition("joint/lid", "open");
    object->updateJointPosition("joint/handle", "open");
  }

  return object;
}

}  // namespace task_builder
}  // namespace mimik
