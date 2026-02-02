#ifndef BACLLIGHT_MODULE_H_
#define BACLLIGHT_MODULE_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createUdeSBacklightModuleBase(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSBacklightModuleCover(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar

#endif  // BACLLIGHT_MODULE_H_
