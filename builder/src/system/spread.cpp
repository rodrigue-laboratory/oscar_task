#include <mimik/task_builder/system/spread.h>

#include <mimik/task_builder/definitions.h>

#include <mimik/task_builder/primitive/approach_retreat_simple.h>
#include <mimik/task_builder/robot/passthrough_controllers.h>

#include <moveit/task_constructor/stages/move_relative.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>

#include <sodf/elements/grasp.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/container.h>
#include <robotiq_2f_gripper_control/conversion.h>

namespace mimik {
namespace task_builder {

SpreadFromPassiveCellSpreader::SpreadFromPassiveCellSpreader(
    const std::string& planning_group,                              //
    const std::string& planning_end_effector,                       //
    const JointPositionControllerID& joint_position_controller_id)  //
  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , joint_position_controller_id_(joint_position_controller_id)
{
}

void SpreadFromPassiveCellSpreader::setup(moveit::task_constructor::ContainerBase& container,             //
                                          moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                          sodf::ObjectMap& object_map,                                    //
                                          const std::string& from,                                        //
                                          const Eigen::Isometry3d& from_offset,                           //
                                          const std::string& to,                                          //
                                          const Eigen::Isometry3d& to_offset,                             //
                                          double pre_approach,                                            //
                                          double approach,                                                //
                                          double pre_retreat,                                             //
                                          double retreat,                                                 //
                                          moveit::task_constructor::Stage::pointer&& spread_stage_ptr)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  std::string from_object_name = std::string(from_object_sv);
  std::string to_object_name = std::string(to_object_sv);

  ROS_ERROR_STREAM("to object = " << to_object_sv);
  ROS_ERROR_STREAM("to element = " << to_element_sv);

  // find objects
  auto from_object = object_map.find(from_object_sv);
  if (from_object == object_map.end() && !from_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

  auto to_object = object_map.find(to_object_sv);
  if (to_object == object_map.end() && !to_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

  // Compute offset base on object map
  Eigen::Isometry3d from_frame_offset = from_offset;
  Eigen::Isometry3d to_frame_offset = to_offset;

  if (!from_element_sv.empty())
    from_frame_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_frame_offset;
  if (!to_element_sv.empty())
    to_frame_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_frame_offset;

  auto move_to_wrapper = std::make_unique<StageWrapper>();
  {
    move_to_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Approach Wrapper
  auto pre_approach_wrapper = std::make_unique<StageWrapper>();
  {
    pre_approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("allow collision (hand,object)");

    stage->allowCollisions(from_object_name, to_object_name, true);
    if (to_object->second->parent())
      stage->allowCollisions(from_object_name, to_object->second->parent()->id(), true);

    pre_approach_wrapper->insertStageAfter(std::move(stage));
  }

  // Approach Wrapper
  auto approach_wrapper = std::make_unique<StageWrapper>();
  {
    approach_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  // Pre-Rtreat Wrapper
  auto pre_retreat_wrapper = std::make_unique<StageWrapper>();
  {
    pre_retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

    auto stage =
        std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>("disallow collision (hand,object)");

    stage->allowCollisions(from_object_name, to_object_name, false);
    if (to_object->second->parent())
      stage->allowCollisions(from_object_name, to_object->second->parent()->id(), false);

    pre_retreat_wrapper->insertStageAfter(std::move(stage));
  }

  // Retreat Wrapper
  auto retreat_wrapper = std::make_unique<StageWrapper>();
  {
    retreat_wrapper->insertCallback(
        passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
  }

  approachRetreat(container,                        //
                  solver,                           //
                  "approach retreat",               //
                  planning_group_,                  //
                  planning_end_effector_,           //
                  std::string(from_object_sv),      //
                  from_frame_offset,                //
                  std::string(to_object_sv),        //
                  to_frame_offset,                  //
                  pre_approach,                     //
                  approach,                         //
                  pre_retreat,                      //
                  retreat,                          //
                  std::move(spread_stage_ptr),      //
                  std::move(move_to_wrapper),       //
                  std::move(pre_approach_wrapper),  //
                  std::move(approach_wrapper),      //
                  std::move(pre_retreat_wrapper),   //
                  std::move(retreat_wrapper));      //
}

void SpreadFromPassiveCellSpreader::setupFromSubstance(
    moveit::task_constructor::ContainerBase& container,                    //
    moveit::task_constructor::solvers::PlannerInterfacePtr solver,         //
    moveit::task_constructor::solvers::PlannerInterfacePtr spread_solver,  //
    sodf::ObjectMap& object_map,                                           //
    const std::string& from,                                               //
    const Eigen::Isometry3d& from_offset,                                  //
    const std::string& to,                                                 //
    const Eigen::Isometry3d& to_offset,                                    //
    double pre_approach,                                                   //
    double approach,                                                       //
    double pre_retreat,                                                    //
    double retreat)
{
  // split object and element
  std::string_view from_object_sv, from_element_sv;
  sodf::splitObjectElement(from, from_object_sv, from_element_sv);

  std::string_view to_object_sv, to_element_sv;
  sodf::splitObjectElement(to, to_object_sv, to_element_sv);

  std::string from_object_name = std::string(from_object_sv);
  std::string to_object_name = std::string(to_object_sv);

  ROS_ERROR_STREAM("to object = " << to_object_sv);
  ROS_ERROR_STREAM("to element = " << to_element_sv);

  // find objects
  auto from_object = object_map.find(from_object_sv);
  if (from_object == object_map.end() && !from_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(from_object_sv));

  auto to_object = object_map.find(to_object_sv);
  if (to_object == object_map.end() && !to_element_sv.empty())
    throw std::runtime_error("Cannot find object: " + std::string(to_object_sv));

  // Compute offset base on object map
  Eigen::Isometry3d from_frame_offset = from_offset;
  Eigen::Isometry3d to_frame_offset = to_offset;

  if (!from_element_sv.empty())
    from_frame_offset = from_object->second->displayInRootEigen(std::string(from_element_sv)) * from_frame_offset;
  if (!to_element_sv.empty())
    to_frame_offset = to_object->second->displayInRootEigen(std::string(to_element_sv)) * to_frame_offset;

  // get container
  auto sodf_container = to_object->second->getElement<sodf::elements::Container>(std::string(to_element_sv));
  if (!container)
    throw std::runtime_error("Cannot find container element: " + std::string(to_element_sv));

  const auto& shape = sodf_container->getShape();
  if (shape.empty())
    throw std::runtime_error("Container has no shape");

  auto cylinder = dynamic_cast<const sodf::geometry::CylinderVolume*>(shape.back().get());
  if (!cylinder)
    throw std::runtime_error("Only cylinder geometry is supported at the moment");

  double radius = cylinder->radius_;
  double offset = 0.01;

  auto spread = std::make_unique<moveit::task_constructor::SerialContainer>("spread");

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = radius - 1.2 * offset;
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = -(0.4 * radius) - (radius - 1.2 * offset);
    direction.vector.y = 0.3 * radius;
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = (0.4 * radius) + (0.45 * radius);
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = -(0.45 * radius) - (0.4 * radius);
    direction.vector.y = -(0.3 * radius) - (0.3 * radius);
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = (0.4 * radius) + (0.45 * radius);
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.y = (0.3 * radius);
    direction.vector.z = -(0.45 * radius) - (radius - 1.5 * offset);
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  /**
   *  Move Relative
   */
  {
    auto stage = std::make_unique<moveit::task_constructor::stages::MoveRelative>("Move Relative", spread_solver);

    geometry_msgs::Vector3Stamped direction;
    direction.header.frame_id = to_object_name;
    direction.vector.z = radius - 1.5 * offset;
    stage->setDirection(direction);
    stage->setDirectionOffset(to_frame_offset);

    stage->setGroup(planning_group_);
    stage->setIKFrame(from_frame_offset, from_object_name);

    passthrough_controllers::executeTrajectory(stage->properties(), joint_position_controller_id_.controller);
    spread->add(std::move(stage));
  }

  setup(container,     //
        solver,        //
        object_map,    //
        from,          //
        from_offset,   //
        to,            //
        to_offset,     //
        pre_approach,  //
        approach,      //
        pre_retreat,   //
        retreat,       //
        std::move(spread));
}

}  // namespace task_builder
}  // namespace mimik
