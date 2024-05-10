#ifndef THERMOCYCLER_H_
#define THERMOCYCLER_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

enum class ThermocyclerState : bool
{
  OPEN,
  CLOSED
};

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                             ThermocyclerState = ThermocyclerState::CLOSED);

}  // namespace task_builder
}  // namespace mimik

#endif  // THERMOCYCLER_H_
