#include <mimik/task_builder/sodf/pcr.h>
#include <sodf/elements/container.h>
#include <sodf/elements/insertion.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createGilsonPcrPlate96SemiSkirted250(const sodf::ObjectID& id, const geometry::Transform& tf,
                                                     const geometry::Mesh& mesh)
{
  auto object = std::make_shared<sodf::Object>(id, tf, mesh);

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/pcr/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Container X96
  {
    // Shape for all containers
    std::vector<geometry::BaseVolumePtr> shape;
    shape.emplace_back(std::make_shared<geometry::SphericalCapVolume>(0.00142, 0.00167));
    shape.emplace_back(std::make_shared<geometry::TruncatedConeVolume>(0.00142, 0.00256, 0.00765));
    shape.emplace_back(std::make_shared<geometry::TruncatedConeVolume>(0.00256, 0.00275, 0.00478));
    shape.emplace_back(std::make_shared<geometry::CylinderVolume>(0.00275, 0.0040));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0.0315, 0.0495, 0.0008);

    double space = 0.009;
    std::string tag;

    char row_name = 'A';
    for (std::size_t row = 1; row < 9; ++row)
    {
      frame.p.y(0.0495);

      for (std::size_t col = 1; col < 13; ++col)
      {
        tag = row_name + std::to_string(col);
        auto tf = geometry::Transform(frame, "container/" + tag, "root");
        std::string element_id = tf.frameId();

        auto element = std::make_unique<elements::Container>(shape, tf);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        frame.p.x(frame.p.x() - space);
      }
      row_name++;
      frame.p.y(frame.p.y() - space);
    }
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
