#pragma once

#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>

#include <mimik/task_builder/system/controller_id.h>

#include <sodf/object.h>

namespace mimik {
namespace task_builder {
namespace biorad {
namespace thermocycler_t100 {

void openLid(moveit::task_constructor::ContainerBase& container, const std::string& planning_group,
             const std::string& robot_eef_link, moveit::task_constructor::solvers::PlannerInterfacePtr solver_lin,
             moveit::task_constructor::solvers::PlannerInterfacePtr solver_circ,
             const JointPositionControllerID& joint_position_id, const RobotiqGripper2f140ID& gripper_id,
             sodf::ObjectMap& object_map, sodf::ObjectID object_id);

void closeLid(moveit::task_constructor::ContainerBase& container, const std::string& planning_group,
              const std::string& planning_eef, const std::string& robot_eef_link,
              moveit::task_constructor::solvers::PlannerInterfacePtr solver_lin,
              const JointPositionControllerID& joint_position_id, const RobotiqGripper2f140ID& gripper_id,
              sodf::ObjectMap& object_map, sodf::ObjectID object_id);

void openLid(moveit::task_constructor::Task& task, const std::string& collision_object_name,
             const std::vector<moveit_msgs::CollisionObject>& lids, const std::string& controller_id);

void closeLid(moveit::task_constructor::Task& task, moveit::task_constructor::Stage* initial_state_ptr,
              const std::string& collision_object_name, const std::vector<moveit_msgs::CollisionObject>& lids,
              const std::string& controller_id);

}  // namespace thermocycler_t100
}  // namespace biorad
}  // namespace task_builder
}  // namespace mimik
