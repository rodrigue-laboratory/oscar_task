#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <mimik/task_builder/system/controller_id.h>
#include <mimik/task_builder/system/insert.h>
#include <mimik/task_builder/system/aspirate_liquid.h>

#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

class ForwardPipetteSequence
{
public:
  struct ApproachRetreatParams
  {
    double insert_pre_approach;
    double insert_approach;
    double insert_pre_retreat;
    double insert_retreat;

    double aspirate_pre_approach;
    double aspirate_approach;
    double aspirate_pre_retreat;
    double aspirate_retreat;
    double aspirate_min_height_from_bottom;        // min distance required before switching to force control
    double aspirate_relative_height_under_liquid;  // target distance wrt. the liquid surface

    double dispense_pre_approach;
    double dispense_approach;
    double dispense_pre_retreat;
    double dispense_retreat;
    double dispense_min_height_from_bottom;        // min distance required before switching to force control
    double dispense_relative_height_under_liquid;  // target distance wrt. the liquid surface

    double eject_pre_approach;
    double eject_approach;
    double eject_pre_retreat;
    double eject_retreat;
  };

  ForwardPipetteSequence(mimik::task_builder::InsertTipToPipette& insert,                //
                         mimik::task_builder::AspirateLiquid& aspirate,                  //
                         mimik::task_builder::DispenseLiquid& dispense,                  //
                         mimik::task_builder::EjectTipToBin& eject,                      //
                         mimik::task_builder::MimikPipetteP200ControllerID pipette_id);  //

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& sodf_map,                                      //
                      const std::string& insert_from,                                 //
                      const std::string& insert_to,                                   //
                      const std::string& aspirate_from,                               //
                      const std::string& aspirate_to,                                 //
                      double volume_offset_1st_stop,                                  //
                      double aspirate_volume,                                         //
                      double aspirate_speed,                                          //
                      double aspirate_back_and_forth,                                 //
                      const ApproachRetreatParams& parameters);                       //

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& sodf_map,                                      //
                      const std::string& insert_from,                                 //
                      const std::string& insert_to,                                   //
                      const std::string& aspirate_from,                               //
                      const std::string& aspirate_to,                                 //
                      const std::string& dispense_from,                               //
                      const std::string& dispense_to,                                 //
                      double volume_offset_1st_stop,                                  //
                      double aspirate_volume,                                         //
                      double aspirate_speed,                                          //
                      double dispense_speed,                                          //
                      double aspirate_back_and_forth,                                 //
                      double dispense_back_and_forth,                                 //
                      const ApproachRetreatParams& parameters);                       //

  void setupAlternate(moveit::task_constructor::ContainerBase& container,             //
                      moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                      sodf::ObjectMap& sodf_map,                                      //
                      const std::string& insert_from,                                 //
                      const std::string& insert_to,                                   //
                      const std::string& aspirate_from,                               //
                      const std::string& aspirate_to,                                 //
                      const std::string& dispense_from,                               //
                      const std::string& dispense_to,                                 //
                      const std::string& eject_from,                                  //
                      const std::string& eject_to,                                    //
                      double volume_offset_1st_stop,                                  //
                      double aspirate_volume,                                         //
                      double aspirate_speed,                                          //
                      double dispense_speed,                                          //
                      double aspirate_back_and_forth,                                 //
                      double dispense_back_and_forth,
                      const ApproachRetreatParams& parameters);  //

protected:
  mimik::task_builder::InsertTipToPipette& insert_;
  mimik::task_builder::AspirateLiquid& aspirate_;
  mimik::task_builder::DispenseLiquid& dispense_;
  mimik::task_builder::EjectTipToBin& eject_;
  mimik::task_builder::MimikPipetteP200ControllerID pipette_id_;
};

}  // namespace task_builder
}  // namespace mimik
