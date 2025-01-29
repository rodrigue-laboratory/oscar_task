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

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
                                   moveit::task_constructor::solvers::PlannerInterfacePtr solver,  //
                                   sodf::ObjectMap& sodf_map,                                      //
                                   const std::string& insert_from,                                 //
                                   const std::string& insert_to,                                   //
                                   const std::string& aspirate_from,                               //
                                   const std::string& aspirate_to,                                 //
                                   double volume_offset_1st_stop,                                  //
                                   double aspirate_volume,                                         //
                                   double aspirate_speed,                                          //
                                   const Parameters& parameters)
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        "",                      //
        "",                      //
        "",                      //
        "",                      //
        volume_offset_1st_stop,  //
        aspirate_volume,         //
        aspirate_speed,          //
        0,                       //
        0.0,                     //
        0.0,                     //
        0.0,                     //
        0.0,                     //
        0,                       //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        dispense_from,           //
        dispense_to,             //
        "",                      //
        "",                      //
        volume_offset_1st_stop,  //
        volume,                  //
        speed,                   //
        0,                       //
        volume,                  //
        speed,                   //
        0.0,                     //
        0.0,                     //
        0,                       //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        dispense_from,           //
        dispense_to,             //
        "",                      //
        "",                      //
        volume_offset_1st_stop,  //
        aspirate_volume,         //
        aspirate_speed,          //
        0,
        dispense_volume,  //
        dispense_speed,   //
        0.0,              //
        0.0,              //
        0,                //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,                    //
        solver,                       //
        sodf_map,                     //
        insert_from,                  //
        insert_to,                    //
        aspirate_from,                //
        aspirate_to,                  //
        dispense_from,                //
        dispense_to,                  //
        "",                           //
        "",                           //
        volume_offset_1st_stop,       //
        aspirate_volume,              //
        aspirate_speed,               //
        aspirate_mix_back_and_forth,  //
        dispense_volume,              //
        dispense_speed,               //
        dispense_mix_volume,          //
        dispense_mix_speed,           //
        dispense_mix_back_and_forth,  //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        dispense_from,           //
        dispense_to,             //
        eject_from,              //
        eject_to,                //
        volume_offset_1st_stop,  //
        volume,                  //
        speed,                   //
        0,                       //
        volume,                  //
        speed,                   //
        0.0,                     //
        0.0,                     //
        0,                       //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        dispense_from,           //
        dispense_to,             //
        eject_from,              //
        eject_to,                //
        volume_offset_1st_stop,  //
        aspirate_volume,         //
        aspirate_speed,          //
        0,
        dispense_volume,  //
        dispense_speed,   //
        0.0,              //
        0.0,              //
        0,                //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)                                   //
{
  setup(container,               //
        solver,                  //
        sodf_map,                //
        insert_from,             //
        insert_to,               //
        aspirate_from,           //
        aspirate_to,             //
        dispense_from,           //
        dispense_to,             //
        eject_from,              //
        eject_to,                //
        volume_offset_1st_stop,  //
        volume,                  //
        speed,                   //
        aspirate_mix_back_and_forth,
        volume,  //
        speed,   //
        0.0,     //
        0.0,     //
        0,       //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  setup(container,                    //
        solver,                       //
        sodf_map,                     //
        insert_from,                  //
        insert_to,                    //
        aspirate_from,                //
        aspirate_to,                  //
        dispense_from,                //
        dispense_to,                  //
        eject_from,                   //
        eject_to,                     //
        volume_offset_1st_stop,       //
        volume,                       //
        speed,                        //
        aspirate_mix_back_and_forth,  //
        volume,                       //
        speed,                        //
        dispense_mix_volume,          //
        dispense_mix_speed,           //
        dispense_mix_back_and_forth,  //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)                                   //
{
  setup(container,                    //
        solver,                       //
        sodf_map,                     //
        insert_from,                  //
        insert_to,                    //
        aspirate_from,                //
        aspirate_to,                  //
        dispense_from,                //
        dispense_to,                  //
        "",                           //
        "",                           //
        volume_offset_1st_stop,       //
        aspirate_volume,              //
        aspirate_speed,               //
        0,                            //
        dispense_volume,              //
        dispense_speed,               //
        dispense_mix_volume,          //
        dispense_mix_speed,           //
        dispense_mix_back_and_forth,  //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)                                   //
{
  setup(container,                    //
        solver,                       //
        sodf_map,                     //
        insert_from,                  //
        insert_to,                    //
        aspirate_from,                //
        aspirate_to,                  //
        dispense_from,                //
        dispense_to,                  //
        eject_from,                   //
        eject_to,                     //
        volume_offset_1st_stop,       //
        volume,                       //
        speed,                        //
        0,                            //
        volume,                       //
        speed,                        //
        dispense_mix_volume,          //
        dispense_mix_speed,           //
        dispense_mix_back_and_forth,  //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)                                   //
{
  setup(container,                    //
        solver,                       //
        sodf_map,                     //
        insert_from,                  //
        insert_to,                    //
        aspirate_from,                //
        aspirate_to,                  //
        dispense_from,                //
        dispense_to,                  //
        eject_from,                   //
        eject_to,                     //
        volume_offset_1st_stop,       //
        aspirate_volume,              //
        aspirate_speed,               //
        0,                            //
        dispense_volume,              //
        dispense_speed,               //
        dispense_mix_volume,          //
        dispense_mix_speed,           //
        dispense_mix_back_and_forth,  //
        parameters);
}

void ForwardPipetteSequence::setup(moveit::task_constructor::ContainerBase& container,             //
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
                                   const Parameters& parameters)
{
  /**
   * Insert Tip to Pipette
   */

  if (!insert_from.empty() && !insert_to.empty())
  {
    if (parameters.insert_approach_contact == ApproachContactType::NO_CONTACT)
    {
      insert_.setupNoContact(container,                                //
                             nullptr,                                  //
                             solver,                                   //
                             sodf_map,                                 //
                             insert_from,                              //
                             parameters.insert_from_offset,            //
                             insert_to,                                //
                             parameters.insert_to_offset,              //
                             parameters.insert_distance.pre_approach,  //
                             parameters.insert_distance.approach,      //
                             parameters.insert_distance.pre_retreat,   //
                             parameters.insert_distance.retreat);      //
    }
    else if (parameters.insert_approach_contact == ApproachContactType::WITH_CONTACT)
    {
      std::runtime_error("ApproachContactType::WITH_CONTACT not implemented");
    }
    else
    {
      std::runtime_error("ApproachContactType::ALTERNATE not implemented");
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
  }
  /**
   * Aspirate
   */
  if (!aspirate_from.empty() && !aspirate_to.empty())

  {
    double volume = aspirate_volume;
    double speed = aspirate_speed;
    size_t back_and_forth = aspirate_mix_back_and_forth;

    if (parameters.aspirate_approach_contact == ApproachContactType::NO_CONTACT)
    {
      aspirate_.setupNoContact(container,                                  //
                               nullptr,                                    //
                               solver,                                     //
                               sodf_map,                                   //
                               aspirate_from,                              //
                               parameters.aspirate_from_offset,            //
                               aspirate_to,                                //
                               parameters.aspirate_to_offset,              //
                               parameters.aspirate_below_liquid_distance,  //
                               parameters.aspirate_distance.pre_approach,  //
                               parameters.aspirate_distance.approach,      //
                               parameters.aspirate_distance.pre_retreat,   //
                               parameters.aspirate_distance.retreat,       //
                               volume,                                     //
                               speed,                                      //
                               back_and_forth);                            //
    }
    else if (parameters.aspirate_approach_contact == ApproachContactType::WITH_CONTACT)
    {
      aspirate_.setupInContact(container,                                  //
                               nullptr,                                    //
                               solver,                                     //
                               sodf_map,                                   //
                               aspirate_from,                              //
                               parameters.aspirate_from_offset,            //
                               aspirate_to,                                //
                               parameters.aspirate_to_offset,              //
                               parameters.aspirate_distance.pre_approach,  //
                               parameters.aspirate_distance.approach,      //
                               parameters.aspirate_distance.pre_retreat,   //
                               parameters.aspirate_distance.retreat,       //
                               parameters.aspirate_contact_force,          //
                               volume,                                     //
                               speed,                                      //
                               back_and_forth);                            //
    }
    else
    {
      aspirate_.setupAlternate(container,                                                       //
                               nullptr,                                                         //
                               solver,                                                          //
                               sodf_map,                                                        //
                               aspirate_from,                                                   //
                               parameters.aspirate_from_offset,                                 //
                               aspirate_to,                                                     //
                               parameters.aspirate_to_offset,                                   //
                               parameters.aspirate_below_liquid_distance,                       //
                               parameters.aspirate_contact_criteria.min_distance_above_bottom,  //
                               parameters.aspirate_distance.pre_approach,                       //
                               parameters.aspirate_distance.approach,                           //
                               parameters.aspirate_distance.pre_retreat,                        //
                               parameters.aspirate_distance.retreat,                            //
                               parameters.aspirate_contact_force,                               //
                               volume,                                                          //
                               speed,                                                           //
                               back_and_forth);                                                 //
    }
  }

  /**
   * Dispense
   */
  if (!dispense_from.empty() && !dispense_to.empty())
  {
    if (parameters.dispense_approach_contact == ApproachContactType::NO_CONTACT)
    {
      dispense_.setupNoContact(container,                                  //
                               nullptr,                                    //
                               solver,                                     //
                               sodf_map,                                   //
                               dispense_from,                              //
                               parameters.dispense_from_offset,            //
                               dispense_to,                                //
                               parameters.dispense_to_offset,              //
                               parameters.dispense_below_liquid_distance,  //
                               parameters.dispense_distance.pre_approach,  //
                               parameters.dispense_distance.approach,      //
                               parameters.dispense_distance.pre_retreat,   //
                               parameters.dispense_distance.retreat,       //
                               dispense_volume,                            //
                               dispense_speed,                             //
                               dispense_mix_volume,                        //
                               dispense_mix_speed,                         //
                               dispense_mix_back_and_forth);               //
    }
    else if (parameters.dispense_approach_contact == ApproachContactType::WITH_CONTACT)
    {
      dispense_.setupInContact(container,                                  //
                               nullptr,                                    //
                               solver,                                     //
                               sodf_map,                                   //
                               dispense_from,                              //
                               parameters.dispense_from_offset,            //
                               dispense_to,                                //
                               parameters.dispense_to_offset,              //
                               parameters.dispense_distance.pre_approach,  //
                               parameters.dispense_distance.approach,      //
                               parameters.dispense_distance.pre_retreat,   //
                               parameters.dispense_distance.retreat,       //
                               parameters.dispense_contact_force,          //
                               dispense_volume,                            //
                               dispense_speed,                             //
                               dispense_mix_volume,                        //
                               dispense_mix_speed,                         //
                               dispense_mix_back_and_forth);               //
    }
    else
    {
      dispense_.setupAlternate(container,                                                       //
                               nullptr,                                                         //
                               solver,                                                          //
                               sodf_map,                                                        //
                               dispense_from,                                                   //
                               parameters.dispense_from_offset,                                 //
                               dispense_to,                                                     //
                               parameters.dispense_to_offset,                                   //
                               parameters.dispense_below_liquid_distance,                       //
                               parameters.dispense_contact_criteria.min_distance_above_bottom,  //
                               parameters.dispense_distance.pre_approach,                       //
                               parameters.dispense_distance.approach,                           //
                               parameters.dispense_distance.pre_retreat,                        //
                               parameters.dispense_distance.retreat,                            //
                               parameters.dispense_contact_force,                               //
                               dispense_volume,                                                 //
                               dispense_speed,                                                  //
                               dispense_mix_volume,                                             //
                               dispense_mix_speed,                                              //
                               dispense_mix_back_and_forth);                                    //
    }
  }

  /**
   * Eject Tip
   */
  if (!eject_from.empty() && !eject_to.empty())
  {
    eject_.setupNoContact(container,                               //
                          solver,                                  //
                          sodf_map,                                //
                          eject_from,                              //
                          parameters.eject_from_offset,            //
                          eject_to,                                //
                          parameters.eject_to_offset,              //
                          parameters.eject_distance.pre_approach,  //
                          parameters.eject_distance.approach,      //
                          parameters.eject_distance.pre_retreat,   //
                          parameters.eject_distance.retreat);
  }
}

}  // namespace task_builder
}  // namespace mimik
