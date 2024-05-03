#ifndef tip_H_
#define tip_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createSarstedtTipRack200(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/sarstedt/"
                                                            "tip_rack_200ul/collision/sarstedt_tip_rack_200ul.stl"));

sodf::ObjectPtr createSarstedtTip200(
    const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
    const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh("package://mimik_description/meshes/sarstedt/tip_200ul/"
                                                            "collision/coarse_70p3030_vB.stl"));

sodf::ObjectPtr createTipRackAdapter200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                        const sodf::geometry::Mesh& mesh = sodf::geometry::Mesh(
                                            "package://mimik_description/meshes/mimik/sarstedt_tip_rack_200ul_adapter/"
                                            "collision/sarstedt_tip_rack_200ul_adapter.stl"));

}  // namespace task_builder
}  // namespace mimik

#endif  // tip_H_
