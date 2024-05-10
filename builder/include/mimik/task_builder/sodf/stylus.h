#ifndef STYLUS_H_
#define STYLUS_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createUdeSStylus(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSStylusAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace mimik

#endif  // STYLUS_H_
