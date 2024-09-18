#pragma once

#include <moveit/robot_state/robot_state.h>

#include <moveit/task_constructor/container.h>
#include <moveit/task_constructor/solvers.h>

#include <mimik/task_builder/system/controller_id.h>
#include <mimik/task_builder/system/insert.h>
#include <mimik/task_builder/system/aspirate_liquid.h>
#include <mimik/task_builder/system/utilities.h>

#include <mimik/task_builder/robot/fzi_cartesian_controllers.h>

#include <sodf/object.h>

namespace mimik {
namespace task_builder {

class ForwardPipetteSequence
{
public:
  struct Parameters
  {
    // insert phase
    ApproachRetreatDistance insert_distance;
    ApproachContactType insert_approach_contact;
    ApproachContactForce insert_contact_force;
    Eigen::Isometry3d insert_from_offset = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d insert_to_offset = Eigen::Isometry3d::Identity();

    // aspirate phase
    ApproachRetreatDistance aspirate_distance;
    ApproachContactType aspirate_approach_contact;
    ApproachContactForce aspirate_contact_force;
    LiquidContactCriteria aspirate_contact_criteria;
    double aspirate_below_liquid_distance;  // POS = inwards liquid, NEG = outwards liquid
    Eigen::Isometry3d aspirate_from_offset = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d aspirate_to_offset =
        Eigen::Isometry3d::Identity();  // wrt. to the liquid surface (minus the offset)
                                        // X points inwards towards the bottom of the container

    // dispense phase
    ApproachRetreatDistance dispense_distance;
    ApproachContactType dispense_approach_contact;
    ApproachContactForce dispense_contact_force;
    LiquidContactCriteria dispense_contact_criteria;
    double dispense_below_liquid_distance;  // POS = inwards liquid, NEG = outwards liquid
    Eigen::Isometry3d dispense_from_offset = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d dispense_to_offset =
        Eigen::Isometry3d::Identity();  // wrt. to the liquid surface (minus the offset)
                                        // X points inwards towards the bottom of the container

    // eject phase
    ApproachRetreatDistance eject_distance;
    Eigen::Isometry3d eject_from_offset = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d eject_to_offset = Eigen::Isometry3d::Identity();
  };

  ForwardPipetteSequence(mimik::task_builder::InsertTipToPipette& insert,                //
                         mimik::task_builder::AspirateLiquid& aspirate,                  //
                         mimik::task_builder::DispenseLiquid& dispense,                  //
                         mimik::task_builder::EjectTipToBin& eject,                      //
                         mimik::task_builder::MimikPipetteP200ControllerID pipette_id);  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             sodf::ObjectMap& sodf_map,                                      //
             const std::string& insert_from,                                 //
             const std::string& insert_to,                                   //
             const std::string& aspirate_from,                               //
             const std::string& aspirate_to,                                 //
             double volume_offset_1st_stop,                                  //
             double aspirate_volume,                                         //
             double aspirate_speed,                                          //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
             moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
             sodf::ObjectMap& sodf_map,                                      //
             const std::string& insert_from,                                 //
             const std::string& insert_to,                                   //
             const std::string& aspirate_from,                               //
             const std::string& aspirate_to,                                 //
             const std::string& dispense_from,                               //
             const std::string& dispense_to,                                 //
             double volume_offset_1st_stop,                                  //
             double volume,                                                  //
             double speed,                                                   //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             std::size_t aspirate_mix_back_and_forth,                        //
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double volume,                                                  //
             double speed,                                                   //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double volume,                                                  //
             double speed,                                                   //
             std::size_t aspirate_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //
                                                                             //
                                                                             //
  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double volume,                                                  //
             double speed,                                                   //
             std::size_t aspirate_mix_back_and_forth,                        //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double volume,                                                  //
             double speed,                                                   //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //

  void setup(moveit::task_constructor::ContainerBase& container,             //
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
             std::size_t aspirate_mix_back_and_forth,                        //
             double dispense_volume,                                         //
             double dispense_speed,                                          //
             double dispense_mix_volume,                                     //
             double dispense_mix_speed,                                      //
             std::size_t dispense_mix_back_and_forth,                        //
             const Parameters& parameters);                                  //
protected:
  mimik::task_builder::InsertTipToPipette& insert_;
  mimik::task_builder::AspirateLiquid& aspirate_;
  mimik::task_builder::DispenseLiquid& dispense_;
  mimik::task_builder::EjectTipToBin& eject_;
  mimik::task_builder::MimikPipetteP200ControllerID pipette_id_;
};

}  // namespace task_builder
}  // namespace mimik
