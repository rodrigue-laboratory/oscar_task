#include <mimik/task_builder/sodf/spreader.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/joint.h>
#include <sodf/conversion.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createUdeSSpreader(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh/handle", "root");
    std::string url =
        "package://mimik_description/meshes/mimik/spreader_robot_tool/collision/cell_spreader_handle_coarse.stl";
    geometry_msgs::Inertia inertia;
    inertia.m = 0.02578;
    inertia.com.x = 0;
    inertia.com.y = 0;
    inertia.com.z = 0.03;

    auto element = std::make_unique<elements::Mesh>(tf, url, inertia);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> PassiveJoint
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, toRadians(-65.29), 0.0);
    frame.p = KDL::Vector(0.0, 0.0, 0.03);

    auto tf = geometry::Transform(frame, "joint/spreader", "root");
    auto joint = KDL::Joint(KDL::Joint::RotY);
    std::map<std::string, double> position_map{
      { "default", toRadians(0.0) },
      { "extended", toRadians(-31.71) },
    };

    auto element = std::make_unique<elements::PassiveJoint>(tf, joint, position_map);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Mesh (spreader + enclosure + 2 dowel pins)
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh/spreader", "joint/spreader");
    std::string url = "package://mimik_description/meshes/mimik/spreader_robot_tool/collision/cell_spreader_coarse.stl";
    geometry_msgs::Inertia inertia;
    inertia.m = 0.04762938 + 0.00161423 + 0.0027;
    inertia.com.x = 0.10799804;  // CoM spreader only
    inertia.com.y = 0.00013576;
    inertia.com.z = -0.00659878;

    auto element = std::make_unique<elements::Mesh>(tf, url, inertia);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, M_PI_2, 0);

    auto tf = geometry::Transform(frame, "insert/handle/into", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(sodf::toRadians(-7.4), sodf::toRadians(65.2891652793), 0);
    // frame.M = KDL::Rotation::RPY(0, -1.1395109, 0);
    frame.p = KDL::Vector(0.1824635, 0.0005507, -0.02886);

    auto tf = geometry::Transform(frame, "insert/tip/into", "joint/spreader");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  // Element -> Grasp
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0, -M_PI_2, 0);
    frame.p = KDL::Vector(0, 0, 0.03);

    auto tf = geometry::Transform(frame, "grasp/handle", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Grasp>(tf, 0.03, 0.03, 4.0, elements::GraspType::PARALLEL_EXTERNAL);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

sodf::ObjectPtr createUdeSSpreaderAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url =
        "package://mimik_description/meshes/mimik/mimik_spreader_adapter/collision/mimik_spreader_adapter_coarse.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement(tf.frameId(), std::move(element)))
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
    frame.p = KDL::Vector(0, 0, 0.005);

    auto tf = geometry::Transform(frame, "insert/enclosure/from", "root");
    std::string element_id = tf.frameId();

    auto element = std::make_unique<elements::Insertion>(tf, 0.032);

    if (!object->addElement(element_id, std::move(element)))
      return nullptr;
  }

  object->init();
  return object;
}

}  // namespace task_builder
}  // namespace mimik
