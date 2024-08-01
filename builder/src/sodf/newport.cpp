#include <mimik/task_builder/sodf/newport.h>
#include <sodf/elements/container.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createNewportOpticalTableVH3660(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");

    auto element = std::make_unique<elements::Mesh>(tf, "package://mimik_description/meshes/empty.stl");

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.p = KDL::Vector(22.5 * 0.0254, 22.5 * 0.0254, 0.0);  // top-left corner
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    const double row_space = 0.0254;
    const double col_space = 0.0254;

    const std::vector<std::string> row_names{ "A",  "B",  "C",  "D",  "E",  "F",  "G",  "H",  "I",  "J",  "K",  "L",
                                              "M",  "N",  "O",  "P",  "Q",  "R",  "S",  "T",  "U",  "V",  "W",  "X",
                                              "Y",  "Z",  "AA", "BB", "CC", "DD", "EE", "FF", "GG", "HH", "II", "JJ",
                                              "KK", "LL", "MM", "NN", "OO", "PP", "QQ", "RR", "SS", "TT" };
    std::string tag;

    for (std::size_t row = 0; row < 46; ++row)
    {
      frame.p.y(22.5 * 0.0254);

      for (std::size_t col = 0; col < 46; ++col)
      {
        tag = row_names[row] + std::to_string(col + 1);
        auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");
        std::string element_id = tf.frameId();

        auto element = std::make_unique<elements::Insertion>(tf, 0.0);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        frame.p.y(frame.p.y() - col_space);
      }

      frame.p.x(frame.p.x() - row_space);
    }
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
