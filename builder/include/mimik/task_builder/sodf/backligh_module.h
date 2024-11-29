#ifndef BACLLIGHT_MODULE_H_
#define BACLLIGHT_MODULE_H_

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

sodf::ObjectPtr createMimikBacklightModuleBase(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createMimikBacklightModuleCover(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace mimik

#endif  // BACLLIGHT_MODULE_H_
