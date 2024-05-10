#ifndef THERMOCYCLER_H_
#define THERMOCYCLER_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}
}  // namespace mimik

#endif  // THERMOCYCLER_H_
