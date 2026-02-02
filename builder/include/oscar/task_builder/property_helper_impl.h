#pragma once

#include <oscar/task_builder/property_helper.h>

// ROS
#include <ros/ros.h>

// Moveit Task Constructor
#include <moveit/task_constructor/properties.h>
#include <moveit_task_constructor_msgs/Property.h>

namespace oscar {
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
  catch (moveit::task_constructor::Property::type_error& e)
  {
    ROS_WARN_STREAM("Type error for property `" << e.name() << "` in stage: " << stage.name() << " (id = " << id << ")");
  }
  catch (boost::bad_any_cast&)
  {
    ROS_WARN_STREAM("Bad anycast `" << name << "` in stage: " << stage.name() << " (id = " << id << ")");
  }

  return success;
}

template <typename T>
bool getPropertyValue(const std::vector<moveit_task_constructor_msgs::Property>& properties, const std::string name,
                      T& value)
{
  bool success = false;

  for (std::size_t i = 0; i < properties.size(); ++i)
  {
    if (properties[i].name.compare(name) != 0)
      continue;

    try
    {
      value = moveit::task_constructor::Property::deserialize<T>(properties[i]);
      return true;
    }
    catch (moveit::task_constructor::Property::undefined& e)
    {
      ROS_WARN_STREAM("Undefined property `" << e.name() << "`");
    }
    catch (moveit::task_constructor::Property::undeclared& e)
    {
      ROS_WARN_STREAM("Undeclared property `" << e.name() << "`");
    }
    catch (moveit::task_constructor::Property::type_error& e)
    {
      ROS_WARN_STREAM("Type error for property `" << e.name() << "`");
    }
    catch (boost::bad_any_cast&)
    {
      ROS_WARN_STREAM("Bad anycast `" << name << "`");
    }
    return false;
  }

  return false;
}

template <typename T>
bool getPropertyValueReverse(const std::vector<moveit_task_constructor_msgs::Property>& properties,
                             const std::string name, T& value)
{
  bool success = false;

  // for (std::size_t i = 0; i < properties.size(); ++i)
  for (auto it = properties.rbegin(); it != properties.rend(); ++it)
  {
    if (it->name.compare(name) != 0)
      continue;

    try
    {
      value = moveit::task_constructor::Property::deserialize<T>(*it);
      return true;
    }
    catch (moveit::task_constructor::Property::undefined& e)
    {
      ROS_WARN_STREAM("Undefined property `" << e.name() << "`");
    }
    catch (moveit::task_constructor::Property::undeclared& e)
    {
      ROS_WARN_STREAM("Undeclared property `" << e.name() << "`");
    }
    catch (moveit::task_constructor::Property::type_error& e)
    {
      ROS_WARN_STREAM("Type error for property `" << e.name() << "`");
    }
    catch (boost::bad_any_cast&)
    {
      ROS_WARN_STREAM("Bad anycast `" << name << "`");
    }

    return false;
  }

  return false;
}

}  // namespace task_builder
}  // namespace oscar
