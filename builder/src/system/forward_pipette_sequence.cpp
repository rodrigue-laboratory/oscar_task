#include <mimik/task_builder/system/forward_pipette_sequence.h>

#include <mimik/task_builder/tool/mimik_pipette_p200.h>

namespace mimik {
namespace task_builder {

ForwardPipetteSequence::ForwardPipetteSequence(mimik::task_builder::InsertTipToPipette& insert,  //
                                               mimik::task_builder::AspirateLiquid& aspirate,    //
                                               mimik::task_builder::DispenseLiquid& dispense,    //
                                               mimik::task_builder::EjectTipToBin& eject,        //
                                               mimik::task_builder::MimikPipetteP200ControllerID pipette_id)
  : insert_(insert), aspirate_(aspirate), dispense_(dispense), eject_(eject), pipette_id_(pipette_id)
{
}

void ForwardPipetteSequence::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                            const ApproachRetreatParams& parameters)
{
  setupAlternate(container,                //
                 solver,                   //
                 sodf_map,                 //
                 insert_from,              //
                 insert_to,                //
                 aspirate_from,            //
                 aspirate_to,              //
                 "",                       //
                 "",                       //
                 "",                       //
                 "",                       //
                 volume_offset_1st_stop,   //
                 aspirate_volume,          //
                 aspirate_speed,           //
                 0.0,                      //
                 aspirate_back_and_forth,  //
                 0.0,                      //
                 parameters);
}

void ForwardPipetteSequence::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                            const ApproachRetreatParams& parameters)

{
  setupAlternate(container,  //
                 solver,     //
                 sodf_map,
                 insert_from,              //
                 insert_to,                //
                 aspirate_from,            //
                 aspirate_to,              //
                 dispense_from,            //
                 dispense_to,              //
                 "",                       //
                 "",                       //
                 volume_offset_1st_stop,   //
                 aspirate_volume,          //
                 aspirate_speed,           //
                 dispense_speed,           //
                 aspirate_back_and_forth,  //
                 dispense_back_and_forth,  //
                 parameters);
}

void ForwardPipetteSequence::setupAlternate(moveit::task_constructor::ContainerBase& container,             //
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
                                            double dispense_back_and_forth,                                 //
                                            const ApproachRetreatParams& parameters)
{
  /**
   * Insert Tip to Pipette
   */
  {
    insert_.setupNoContact(container,                       //
                           nullptr,                         //
                           solver,                          //
                           sodf_map,                        //
                           insert_from,                     //
                           insert_to,                       //
                           parameters.insert_pre_approach,  //
                           parameters.insert_approach,      //
                           parameters.insert_pre_retreat,   //
                           parameters.insert_retreat);      //
  }

  /**
   * Move to First Stop Pipette
   */
  {
    auto stage = mimik::task_builder::pipette_p200::moveToFirstStop("move to 1st stop", pipette_id_.send_command,
                                                                    volume_offset_1st_stop,
                                                                    mimik::task_builder::pipette_p200::MAX_SPEED);
    container.add(std::move(stage));
  }

  /**
   * Aspirate
   */
  {
    double volume = aspirate_volume;
    double speed = aspirate_speed;
    size_t back_and_forth = aspirate_back_and_forth;

    aspirate_.setupAlternate(container,                                         //
                             nullptr,                                           //
                             solver,                                            //
                             sodf_map,                                          //
                             aspirate_from,                                     //
                             aspirate_to,                                       //
                             parameters.aspirate_pre_approach,                  //
                             parameters.aspirate_approach,                      //
                             parameters.aspirate_pre_retreat,                   //
                             parameters.aspirate_retreat,                       //
                             parameters.aspirate_min_height_from_bottom,        //
                             parameters.aspirate_relative_height_under_liquid,  //
                             volume,                                            //
                             speed,                                             //
                             back_and_forth);                                   //
  }

  /**
   * Dispense
   */
  if (!dispense_from.empty() && !dispense_to.empty())
  {
    double volume = aspirate_volume + volume_offset_1st_stop;
    double speed = dispense_speed;
    size_t back_and_forth = dispense_back_and_forth;

    dispense_.setupAlternate(container,                                         //
                             nullptr,                                           //
                             solver,                                            //
                             sodf_map,                                          //
                             dispense_from,                                     //
                             dispense_to,                                       //
                             parameters.dispense_pre_approach,                  //
                             parameters.dispense_approach,                      //
                             parameters.dispense_pre_retreat,                   //
                             parameters.dispense_retreat,                       //
                             parameters.dispense_min_height_from_bottom,        //
                             parameters.dispense_relative_height_under_liquid,  //
                             volume,                                            //
                             speed,                                             //
                             back_and_forth);                                   //
  }

  /**
   * Eject Tip
   */
  if (!eject_from.empty() && !eject_to.empty())
  {
    eject_.setupNoContact(container,                      //
                          solver,                         //
                          sodf_map,                       //
                          eject_from,                     //
                          eject_to,                       //
                          parameters.eject_pre_approach,  //
                          parameters.eject_approach,      //
                          parameters.eject_pre_retreat,   //
                          parameters.eject_retreat);
  }
}

}  // namespace task_builder
}  // namespace mimik
