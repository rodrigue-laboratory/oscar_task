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

        // with calibration
        if (tag == "GG8")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.241262, 0.420167 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "GG12")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.241377, 0.318934 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "LL22")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.368363, 0.064663 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "JJ24")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.31789, 0.0136876 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "V8")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(0.0383489, 0.419425 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "T12")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(0.0889037, 0.318546 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "EE17")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.190696, 0.190907 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        else if (tag == "II19")
        {
          KDL::Frame frame;
          frame.p = KDL::Vector(-0.292296, 0.139831 - 0.0254, 0.0);
          frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
          auto tf = geometry::Transform(frame, "insert/" + tag + "/from", "root");

          auto element = std::make_unique<elements::Insertion>(tf, 0.0);
          if (!object->addElement(tf.frameId(), std::move(element)))
            return nullptr;
        }
        // no calibration, theoretical
        else
        {
          if (!object->addElement(element_id, std::move(element)))
            return nullptr;
        }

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
