#include <oscar/task_builder/sodf/pcr.h>
#include <sodf/elements/container.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createGilsonPcrPlate96SemiSkirted250(const sodf::ObjectID& id, const geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://oscar_description/meshes/eppendorf/pcr_plate_96_250ul_hs/collision/coarse.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/bottom/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.0203);

    auto tf = geometry::Transform(frame, "insert/top/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.0203);

    auto tf = geometry::Transform(frame, "insert/top/from", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, M_PI_2);
    frame.p = KDL::Vector(0, 0, 0.01585);

    auto tf = geometry::Transform(frame, "grasp/narrow", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.0822, 0.0077, 2.0, elements::GraspType::PARALLEL_EXTERNAL);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.01585);

    auto tf = geometry::Transform(frame, "grasp/wide", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.1237, 0.0077, 2.0, elements::GraspType::PARALLEL_EXTERNAL);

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

        frame.p.y(frame.p.y() - space);
      }
      row_name++;
      frame.p.x(frame.p.x() - space);
    }
  }

  object->init();
  return object;
}

sodf::ObjectPtr createBioradArchedPCRLid96(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                           const std::string& mesh_url)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    geometry_msgs::Inertia inertia;
    inertia.m = 0.05362;
    inertia.com.x = 0;
    inertia.com.y = 0;
    inertia.com.z = 0.007656;

    auto element = std::make_unique<elements::Mesh>(tf, mesh_url, inertia);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/bottom/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.00475);

    auto tf = geometry::Transform(frame, "insert/lid/bottom/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, M_PI_2);
    frame.p = KDL::Vector(0, 0, 0.00475);

    auto tf = geometry::Transform(frame, "grasp/narrow", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.0828, 0.007625, 2.0, elements::GraspType::PARALLEL_EXTERNAL);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.00475);

    auto tf = geometry::Transform(frame, "grasp/wide", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.124, 0.007625, 2.0, elements::GraspType::PARALLEL_EXTERNAL);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace oscar
