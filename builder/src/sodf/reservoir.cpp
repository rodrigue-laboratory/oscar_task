#include <mimik/task_builder/sodf/reservoir.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/container.h>
#include <sodf/elements/mesh.h>
#include <sodf/conversion.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createJVLABReagentReservoir50ml(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/jvlab/reagent_reservoir/collision/reagent_reservoir_50ml.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/base/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Container
  {
    std::vector<geometry::BaseVolumePtr> shape;
    shape.emplace_back(std::make_shared<geometry::RectangularPrismVolume>(0.043, 0.121, 0.026));  // approximation

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.013875, 0.001, 0.0004);

    auto tf = geometry::Transform(frame, "container", "root");

    auto element = std::make_unique<elements::Container>(shape, tf);
  }
  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
