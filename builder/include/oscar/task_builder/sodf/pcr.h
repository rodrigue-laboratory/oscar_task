#ifndef PCR_H_
#define PCR_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createGilsonPcrPlate96SemiSkirted250(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createBioradArchedPCRLid96(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                           const std::string& = "package://oscar_description/meshes/biorad/"
                                                                "arched_pcr_lid_96_well/collision/bb12.stl");

}  // namespace task_builder
}  // namespace oscar

#endif  // PCR_H_
