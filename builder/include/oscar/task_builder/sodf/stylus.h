#ifndef STYLUS_H_
#define STYLUS_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createUdeSStylus(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSStylusAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar

#endif  // STYLUS_H_
