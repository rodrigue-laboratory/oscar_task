#ifndef TUBE_H_
#define TUBE_H_

#include <sodf/object.h>

namespace oscar {
namespace task_builder {

sodf::ObjectPtr createAxygenMicroTube1p7mL(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createAxygenPCRTube200uL(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSAluminumTubeRack(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

sodf::ObjectPtr createUdeSAluminumTubeRackAdapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar

#endif  // TUBE_H_
