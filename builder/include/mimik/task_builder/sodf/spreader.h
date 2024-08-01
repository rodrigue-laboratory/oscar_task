#pragma once

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createUdeSSpreader(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSSpreaderAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace mimik
