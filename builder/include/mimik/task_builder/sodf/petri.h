#pragma once

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createSarstedtPetriDish82p1473(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);
sodf::ObjectPtr createSarstedtPetriDishLid82p1473(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createSarstedtPetriDishAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);
sodf::ObjectPtr createSarstedtPetriDishLidAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace mimik
