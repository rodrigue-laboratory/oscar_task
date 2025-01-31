#include <mimik/task_builder/sodf/electrophoresis.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/container.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createBioradMiniSubCellGT(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);
  // Element -> Mesh
  {
    KDL::Frame frame;
    // TODO remove when table is calibrated
    frame.p = KDL::Vector(0.0, 0.003, 0.0);

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/biorad/mini_sub_cell_gt/collision/60.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Container
  {
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::CylinderVolume>(0.011, 0.03175));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    // frame.p = KDL::Vector(0.01979, -0.04065, 0.0393585);
    frame.p = KDL::Vector(0.02116, -0.04065, 0.0393585);

    double row_space = 0.009;

    char row_name = 'A';
    for (std::size_t row = 1; row < 7; ++row)
    {
      // frame.p.y(0.041402);
      frame.p.y(0.040454);

      for (std::size_t col = 1; col < 2; ++col)
      {
        std::string tag = row_name + std::to_string(col);
        auto tf = geometry::Transform(frame, "container/" + tag, "root");
        std::string element_id = tf.frameId();

        auto element = std::make_unique<elements::Container>(shape, tf);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;
      }
      row_name++;
      frame.p.x(frame.p.x() - row_space);
    }
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
