#include <mimik/task_builder/sodf/thermocycler.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/insertion.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                             const sodf::geometry::Mesh& mesh)
{
  auto object = std::make_shared<sodf::Object>(id, tf, mesh);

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
  return object;
}

}  // namespace task_builder
}  // namespace mimik
