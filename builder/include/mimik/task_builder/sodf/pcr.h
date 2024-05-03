#ifndef PCR_H_
#define PCR_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createGilsonPcrPlate96SemiSkirted250(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/eppendorf/"
                                                            "pcr_plate_96_250ul_hs/collision/coarse.stl"));

}
}  // namespace mimik

#endif  // PCR_H_
