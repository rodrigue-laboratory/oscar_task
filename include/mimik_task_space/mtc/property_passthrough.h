#ifndef PROPERTY_PASSTHROUGH_H_
#define PROPERTY_PASSTHROUGH_H_

#include <moveit/task_constructor/stage.h>

#include <moveit/task_constructor/storage.h>
#include <moveit/task_constructor/stage.h>

namespace moveit {
namespace task_constructor {
namespace stages {

class PropertyPassThrough : public PropagatingEitherWay
{
public:
  PropertyPassThrough(const std::string& name = "property passthrough");

  void computeForward(const InterfaceState& from) override;
  void computeBackward(const InterfaceState& to) override;
};
}  // namespace stages
}  // namespace task_constructor
}  // namespace moveit

#endif  // PROPERTY_PASSTHROUGH_H_
