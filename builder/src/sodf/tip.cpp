#include <mimik/task_builder/sodf/tip.h>

#include <sodf/elements/insertion.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createSarstedtTipRack200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url =
        "package://mimik_description/meshes/sarstedt/tip_rack_200ul/collision/sarstedt_tip_rack_200ul.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/rack/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/rack/from", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  //
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0.0315, 0.0495, 0.038);

    double space = 0.009;
    std::string tag;

    char row_name = 'A';
    for (std::size_t row = 1; row < 9; ++row)
    {
      frame.p.y(0.0495);

      for (std::size_t col = 1; col < 13; ++col)
      {
        tag = row_name + std::to_string(col);

        // into
        frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
        auto tf1 = geometry::Transform(frame, "insert/tip/" + tag + "/into", "root");
        std::string element_id = tf1.frameId();

        auto element = std::make_unique<elements::Insertion>(tf1, 0.0);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        // from
        frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
        auto tf2 = geometry::Transform(frame, "insert/tip/" + tag + "/from", "root");
        element_id = tf2.frameId();

        element = std::make_unique<elements::Insertion>(tf2, 0.0);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        frame.p.y(frame.p.y() - space);
      }
      row_name++;
      frame.p.x(frame.p.x() - space);
    }
  }

  object->init();
  return object;
}

sodf::ObjectPtr createSarstedtTip200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/sarstedt/tip_200ul/collision/coarse_70p3030_vB.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/tip/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.0458);

    // into
    auto tf1 = geometry::Transform(frame, "insert/head/top/into", "root");
    auto element = std::make_unique<elements::Insertion>(tf1, 0.0);
    std::string element_id = tf1.frameId();

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;

    // from
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    auto tf2 = geometry::Transform(frame, "insert/head/top/from", "root");
    element_id = tf2.frameId();

    element = std::make_unique<elements::Insertion>(tf2, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.03375);

    // into
    auto tf1 = geometry::Transform(frame, "insert/head/bottom/into", "root");
    auto element = std::make_unique<elements::Insertion>(tf1, 0.0);
    std::string element_id = tf1.frameId();

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;

    // from
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    auto tf2 = geometry::Transform(frame, "insert/head/bottom/from", "root");
    element_id = tf2.frameId();

    element = std::make_unique<elements::Insertion>(tf2, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

sodf::ObjectPtr createTipRackAdapter200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/mimik/sarstedt_tip_rack_200ul_adapter/collision/"
                      "sarstedt_tip_rack_200ul_adapter.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.005);

    // into
    auto tf1 = geometry::Transform(frame, "insert/rack/into", "root");
    auto element = std::make_unique<elements::Insertion>(tf1, 0.0);
    std::string element_id = tf1.frameId();

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;

    // from
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    auto tf2 = geometry::Transform(frame, "insert/rack/from", "root");
    element_id = tf2.frameId();

    element = std::make_unique<elements::Insertion>(tf2, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0, 0.0508, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit1/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit2
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0, -0.0508, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit2/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
