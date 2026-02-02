#include <oscar/task_builder/system/push_button.h>

#include <oscar/task_builder/primitive/approach_retreat_simple.h>
#include <oscar/task_builder/stage_wrapper.h>
#include <oscar/task_builder/robot/passthrough_controllers.h>

#include <sodf/elements/button.h>
#include <sodf/elements/touchscreen.h>

#include <moveit/task_constructor/stages/modify_planning_scene.h>

namespace oscar {
namespace task_builder {

PushButtonFromStylus::PushButtonFromStylus(const std::string& planning_group,         //
                                           const std::string& planning_end_effector,  //
                                           const JointPositionControllerID& joint_position_controller_id)
  : planning_group_(planning_group)
  , planning_end_effector_(planning_end_effector)
  , joint_position_controller_id_(joint_position_controller_id)
{
}

void PushButtonFromStylus::pushButton(moveit::task_constructor::ContainerBase& container,             //
                                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                      sodf::ObjectMap& object_map,
                                      const std::string& from,  //
                                      const std::string& to,    //
                                      const Eigen::Isometry3d& to_offset, double approach, double retreat)
{
}

void PushButtonFromStylus::pushTouchscreenButtonSequence(moveit::task_constructor::ContainerBase& container,  //
                                                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                                         sodf::ObjectMap& object_map,                  //
                                                         const std::string& from,                      //
                                                         const std::string& to,                        //
                                                         const Eigen::Isometry3d& to_offset,           //
                                                         const std::string& end_state,                 //
                                                         const std::vector<std::string>& end_actions,  //
                                                         double approach,                              //
                                                         double retreat)
{
  pushTouchscreenButtonSequence(container,                      //
                                solver,                         //
                                object_map,                     //
                                from,                           //
                                Eigen::Isometry3d::Identity(),  //
                                to,                             //
                                to_offset,                      //
                                end_state,                      //
                                end_actions,                    //
                                approach,                       //
                                retreat);
}

void PushButtonFromStylus::pushTouchscreenButtonSequence(moveit::task_constructor::ContainerBase& container,  //
                                                         moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                                         sodf::ObjectMap& object_map,                  //
                                                         const std::string& from,                      //
                                                         const Eigen::Isometry3d& from_offset,         //
                                                         const std::string& to,                        //
                                                         const Eigen::Isometry3d& to_offset,           //
                                                         const std::string& end_state,                 //
                                                         const std::vector<std::string>& end_actions,  //
                                                         double approach,                              //
                                                         double retreat)
{
  std::string from_object_name, from_element_name;
  sodf::splitObjectElement(from, from_object_name, from_element_name);

  std::string to_object_name, to_element_name;
  sodf::splitObjectElement(to, to_object_name, to_element_name);

  // find objects
  auto from_object = object_map.find(from_object_name);
  if (from_object == object_map.end() && !from_element_name.empty())
    throw std::runtime_error("Cannot find object: " + from_object_name);

  auto to_object = object_map.find(to_object_name);
  if (to_object == object_map.end())
    throw std::runtime_error("Cannot find object: " + to_object_name);

  // Compute offset base on object map
  Eigen::Isometry3d from_offset_object = from_offset;

  if (!from_element_name.empty())
    from_offset_object = from_object->second->displayInRootEigen(from_element_name) * from_offset;

  //
  auto touchscreen = to_object->second->getElement<sodf::elements::Touchscreen>(to_element_name);
  if (!touchscreen)
    throw std::runtime_error("Cannot find touchscreen element: " + to_element_name);

  auto actions = touchscreen->computeActions(end_state, end_actions);

  for (const auto& element_name : actions.elements)
  {
    // Get Button
    auto button = to_object->second->getElement<sodf::elements::Button>(element_name);
    if (!button)
      throw std::runtime_error("Cannot find button element: " + element_name);

    Eigen::Isometry3d offset_button = to_object->second->displayInRootEigen(element_name);
    offset_button = offset_button * to_offset;

    auto move_to_wrapper = std::make_unique<StageWrapper>();
    {
      move_to_wrapper->insertCallback(
          passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));
    }

    // Approach Wrapper
    auto approach_wrapper = std::make_unique<StageWrapper>();
    {
      approach_wrapper->insertCallback(
          passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

      approach_wrapper->insertCallback(
          [&element_name](moveit::task_constructor::Stage& stage) { stage.setName("push " + element_name); });

      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
          "allow collision (thermocycler,stylus)");

      stage->allowCollisions(to_object_name, from_object_name, true);

      approach_wrapper->insertStageBefore(std::move(stage));
    }

    // Retreat Wrapper
    auto retreat_wrapper = std::make_unique<StageWrapper>();
    {
      retreat_wrapper->insertCallback(
          passthrough_controllers::executeTrajectory(joint_position_controller_id_.controller));

      auto stage = std::make_unique<moveit::task_constructor::stages::ModifyPlanningScene>(
          "disallow collision (thermocycler,stylus)");

      stage->allowCollisions(to_object_name, from_object_name, false);

      retreat_wrapper->insertStageAfter(std::move(stage));
    }

    approachRetreat(container,                    //
                    solver,                       //
                    "approach retreat",           //
                    planning_group_,              //
                    planning_end_effector_,       //
                    from_object_name,             //
                    from_offset_object,           //
                    to_object_name,               //
                    offset_button,                //
                    approach,                     //
                    retreat,                      //
                    nullptr,                      //
                    std::move(move_to_wrapper),   //
                    std::move(approach_wrapper),  //
                    std::move(retreat_wrapper));  //
  }

  touchscreen->setCurrentState(actions.final_state);

  // Get Touchscreen
}

}  // namespace task_builder
}  // namespace oscar
