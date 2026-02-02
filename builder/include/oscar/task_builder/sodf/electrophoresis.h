#ifndef ELECTROPHORESIS_H_
#define ELECTROPHORESIS_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createBioradMiniSubCellGT(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar

#endif  // ELECTROPHORESIS_H_
