#include <mimik/task_builder/sodf/pcr.h>
#include <sodf/elements/container.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createUdeSStylus(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/mimik/stylus_robot_tool/collision/60.stl";
    geometry_msgs::Inertia inertia;
    inertia.m = 0.03337;
    inertia.com.x = 0;
    inertia.com.y = 0;
    inertia.com.z = 0.05351;

    auto element = std::make_unique<elements::Mesh>(tf, url, inertia);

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

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.06);

    auto tf = geometry::Transform(frame, "grasp/head", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.03, 0.05, 4.0, elements::GraspType::PARALLEL_EXTERNAL);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

sodf::ObjectPtr createUdeSStylusAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/mimik/stylus_adapter/collision/44.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.0254, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit1/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit2
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.0254, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit2/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit3
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0254, 0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit3/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit4
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0254, -0.0254, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit4/into", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.01);

    auto tf = geometry::Transform(frame, "insert/stylus/tip/from", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.055);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
