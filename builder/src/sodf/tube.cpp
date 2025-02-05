#include <mimik/task_builder/sodf/tube.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/container.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createAxygenMicroTube1p7mL(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/axygen/microtube_mct175c/collision/44.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Container X96
  {
    // Shape for all containers
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::SphericalCapVolume>(0.0017, 0.001));
    shape.push_back(std::make_shared<geometry::TruncatedConeVolume>(0.0017, 0.0044, 0.016));
    shape.push_back(std::make_shared<geometry::TruncatedConeVolume>(0.0044, 0.0045, 0.021));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.001);

    auto tf = geometry::Transform(frame, "container", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Container>(shape, tf);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

sodf::ObjectPtr createAxygenPCRTube200uL(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url =
        "package://mimik_description/meshes/axygen/pcrtube_pcr02c/collision/axygen_pcrtube_pcr02c_coarse.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Container X96
  {
    // Shape for all containers
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::SphericalCapVolume>(0.0017 / 2.0, 0.001 / 2.0));
    shape.push_back(std::make_shared<geometry::TruncatedConeVolume>(0.0017 / 2.0, 0.0044 / 2.0, 0.016 / 2.0));
    shape.push_back(std::make_shared<geometry::TruncatedConeVolume>(0.0044 / 2.0, 0.0045 / 2.0, 0.021 / 2.0));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.000175);

    auto tf = geometry::Transform(frame, "container", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Container>(shape, tf);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

sodf::ObjectPtr createUdeSAluminumTubeRack(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);
  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url =
        "package://mimik_description/meshes/udes/aluminium_tube_rack/collision/aluminum_bloc_tube_coarse_3k.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/frame/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.05497195, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit1/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit2
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.05497195, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit2/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit3
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.04662805, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit3/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit4
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.04662805, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit4/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element A1-5 to K1-5 excluding B-D-F-H-J -> Container 1.7mL
  {
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::CylinderVolume>(0.0111125 / 2.0, 0.0317611));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0.05617845, 0.041402, 0.00316387);

    std::vector<double> col_spaces = { 0.020701, 0.020701, 0.020, 0.020, 0 };
    double row_space = 0.0201168;

    char row_name = 'A';
    for (std::size_t row = 1; row < 7; ++row)
    {
      frame.p.y(0.041402);

      for (std::size_t col = 1; col < 6; ++col)
      {
        std::string tag = row_name + std::to_string(col);
        auto tf = geometry::Transform(frame, "container/" + tag, "root");
        std::string element_id = tf.frameId();

        auto element = std::make_unique<elements::Container>(shape, tf);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        frame.p.y(frame.p.y() - col_spaces[col - 1]);
      }
      row_name++;
      row_name++;
      frame.p.x(frame.p.x() - row_space);
    }
  }
  // Element B1-4 to J1-4 excluding A-C-E-G-I -> Container 200uL
  {
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::CylinderVolume>(0.00635 / 2.0, 0.01549673));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0.04612005000, 0.03105150000, 0.019428);

    double col_space = 0.01998980000;
    double row_space = 0.02062480000;

    char row_name = 'B';
    for (std::size_t row = 1; row < 6; ++row)
    {
      frame.p.y(0.03105150000);

      for (std::size_t col = 1; col < 5; ++col)
      {
        std::string tag = row_name + std::to_string(col);
        auto tf = geometry::Transform(frame, "container/" + tag, "root");
        std::string element_id = tf.frameId();

        auto element = std::make_unique<elements::Container>(shape, tf);

        if (!object->addElement(element_id, std::move(element)))
          return nullptr;

        frame.p.y(frame.p.y() - col_space);
      }
      row_name++;
      row_name++;
      frame.p.x(frame.p.x() - row_space);
    }
  }

  // Element L1 to L8 -> Container 200uL
  {
    std::vector<geometry::BaseVolumePtr> shape;
    shape.push_back(std::make_shared<geometry::CylinderVolume>(0.00635 / 2.0, 0.01549673));

    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(-0.0585597, 0.0315, 0.019428);

    double col_space = 0.009;

    char row_name = 'L';
    for (std::size_t col = 1; col < 9; ++col)
    {
      std::string tag = row_name + std::to_string(col);
      auto tf = geometry::Transform(frame, "container/" + tag, "root");
      std::string element_id = tf.frameId();

      auto element = std::make_unique<elements::Container>(shape, tf);

      if (!object->addElement(element_id, std::move(element)))
        return nullptr;

      frame.p.y(frame.p.y() - col_space);
    }
  }

  object->init();
  return object;
}

sodf::ObjectPtr createUdeSAluminumTubeRackAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);
  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/mimik/udes_aluminium_tube_rack_adapter/collision/500.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.005);

    auto tf = geometry::Transform(frame, "insert/tube_rack/from", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.1016, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit1/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit2
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.1016, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit2/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit3
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.1016, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit3/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit4
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.1016, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit4/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1 Aluminium Bloc
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.0508, 0.0254, 0.005);

    auto tf = geometry::Transform(frame, "insert/tube-rack/fit1/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.008);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit2 Aluminium Bloc
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.0508, -0.0254, 0.005);

    auto tf = geometry::Transform(frame, "insert/tube-rack/fit2/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.008);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit3 Aluminium Bloc
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0508, 0.0254, 0.005);

    auto tf = geometry::Transform(frame, "insert/tube-rack/fit3/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.008);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }
  // Element -> Insertion Fit4 Aluminium Bloc
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0508, -0.0254, 0.005);

    auto tf = geometry::Transform(frame, "insert/tube-rack/fit4/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.008);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
