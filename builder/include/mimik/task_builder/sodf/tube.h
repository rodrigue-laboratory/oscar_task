#ifndef TUBE_H_
#define TUBE_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createAxygenMicroTube1p7mL(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/axygen/"
                                                            "microtube_mct175c/collision/44.stl"));

sodf::ObjectPtr createUdeSAluminumTubeRack(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/udes/"
                                                            "aluminium_tube_rack/collision/596.stl"));

sodf::ObjectPtr createUdeSAluminumTubeRackAdapter(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/udes/"
                                                            "aluminium_tube_rack_adapter/collision/44.stl"));

}  // namespace task_builder
}  // namespace mimik

#endif  // TUBE_H_
