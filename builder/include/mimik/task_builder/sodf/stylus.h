#ifndef STYLUS_H_
#define STYLUS_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr
createUdeSStylus(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                 const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/mimik/"
                                                                         "stylus_robot_tool/collision/stylus_p24.stl"));

sodf::ObjectPtr createUdeSStylusAdapter(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/mimik/stylus_adapter/"
                                                            "collision/adapter_p24.stl"));

}  // namespace task_builder
}  // namespace mimik

#endif  // STYLUS_H_
