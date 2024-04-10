#pragma once

#include <mimik/task_builder/property_helper.h>

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/properties.h>

namespace mimik {
namespace task_builder {

template <typename T>
bool getPropertyValue(const moveit::task_constructor::Stage& stage, const std::string name, T& value)
{
  bool success = false;
  uint32_t id = stage.introspectionId();

  try
  {
    value = stage.properties().get<T>(name);
    success = true;
  }
  catch (moveit::task_constructor::Property::undefined& e)
  {
    ROS_WARN_STREAM("Undefined property `" << e.name() << "` in stage: " << stage.name() << "( id = " << id << ")");
  }
  catch (moveit::task_constructor::Property::undeclared& e)
  {
    ROS_WARN_STREAM("Undeclared property `" << e.name() << "` in stage: " << stage.name() << " (id = " << id << ")");
  }
  catch (boost::bad_any_cast&)
  {
    ROS_WARN_STREAM("Bad anycast `" << name << "` in stage: " << stage.name() << " (id = " << id << ")");
  }

  return success;
}

}  // namespace task_builder
}  // namespace mimik
