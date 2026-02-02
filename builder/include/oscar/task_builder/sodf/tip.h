#ifndef tip_H_
#define tip_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createSarstedtTipRack200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createSarstedtTip200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createTipRackAdapter200(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar

#endif  // tip_H_
