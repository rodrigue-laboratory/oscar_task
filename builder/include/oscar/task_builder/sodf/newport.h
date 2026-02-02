#pragma once

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createNewportOpticalTableVH3660(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar
