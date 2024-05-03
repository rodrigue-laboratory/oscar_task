#ifndef THERMOCYCLER_H_
#define THERMOCYCLER_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createBioradThermocyclerT100(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/biorad/"
                                                            "thermocycler_t100/collision/base_1k_4.stl"));

}
}  // namespace mimik

#endif  // THERMOCYCLER_H_
