#pragma once

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createJVLABReagentReservoir50ml(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace mimik
