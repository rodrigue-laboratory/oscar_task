#include <mimik/task_builder/sodf/thermocycler.h>
#include <sodf/elements/touchscreen.h>
#include <sodf/elements/insertion.h>
#include <sodf/elements/joint.h>
#include <sodf/elements/mesh.h>
#include <sodf/elements/button.h>
#include <enum.h>

using namespace sodf;

namespace mimik {
namespace task_builder {

BETTER_ENUM(HMIStates,                           //
            int,                                 //
            home = 0,                            //
            incubate,                            //
            saved_protocols,                     //
            incubate_bloc_temperature_keyboard,  //
            incubate_hold_time_keyboard,         //
            incubate_lid_time_keyboard,          //
            run,                                 //
            run_cancelled,                       //
            popup_before_canceling_run           //
);

BETTER_ENUM(HMIActions,
            int,  //
            // home
            incubate = HMIStates::_size(),  //
            saved_protocols,                //
            run,                            //

            // General Numeric Keyboard
            zero,        //
            one,         //
            two,         //
            three,       //
            four,        //
            five,        //
            six,         //
            seven,       //
            eight,       //
            nine,        //
            dot,         //
            infinity,    //
            plus_minus,  //
            backspace,
            cancel,  //
            ok,      //

            // Incubate
            bloc_temperature,  //
            hold_time,         //
            lid_time);         //

behavior::Action actionFromStringCallback(const std::string& action_string)
{
  auto action = HMIActions::_from_string(action_string.c_str());

  return action._to_integral();
}

behavior::State stateFromStringCallback(const std::string& state_string)
{
  auto state = HMIStates::_from_string(state_string.c_str());

  return state._to_integral();
}

ElementID hmiActionToElement(behavior::Action integral)
{
  std::cout << "peach" << std::endl;
  HMIActions action = HMIActions::_from_integral(integral);
  std::cout << "zelda" << std::endl;

  // return hmiActionToElement(action);
  const std::string tag = "button/";
  return tag + action._to_string();
}

// ElementID hmiActionToElement(HMIActions action)
// {
//   std::cout << "oh my" << std::endl;
// }

bool createHMIButtons(sodf::ObjectPtr& object)
{
  for (HMIActions action : HMIActions::_values())
  {
    std::cout << "jog" << std::endl;
    auto button_element = hmiActionToElement(action._to_integral());
    std::cout << "mario" << std::endl;

    KDL::Frame frame;

    switch (action)
    {
      case HMIActions::incubate:
        frame.p = KDL::Vector(0, -0.01425, -0.0026);
        break;
      case HMIActions::saved_protocols:
        frame.p = KDL::Vector(0, 0.01325, -0.0026);
        break;
      case HMIActions::run:
        frame.p = KDL::Vector(0, -0.04675, -0.0379);
        break;

      // Not tested
      case HMIActions::zero:
        frame.p = KDL::Vector(0, 0, -0.01);
        break;
      case HMIActions::one:
        frame.p = KDL::Vector(0, 0.01, 0.015);
        break;
      case HMIActions::two:
        frame.p = KDL::Vector(0, 0, 0.015);
        break;
      case HMIActions::three:
        frame.p = KDL::Vector(0, -0.01, 0.015);
        break;
      // Not tested
      case HMIActions::seven:
        frame.p = KDL::Vector(0, 0.01, -0.005);
        break;
      case HMIActions::ok:
        frame.p = KDL::Vector(0, -0.01, -0.025);
        break;
      case HMIActions::hold_time:
        frame.p = KDL::Vector(0, 0.01, -0.005);
        break;
    }

    auto element_id = hmiActionToElement(action);

    auto tf = geometry::Transform(frame, element_id, "touchscreen/center");
    auto element = std::make_unique<elements::Button>(tf, 0.0);

    if (!object->addElement(element_id, std::move(element)))
      return false;
  }

  return true;
}

bool addTouchscreenElements(sodf::ObjectPtr& object);

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                             ThermocyclerState state)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh/base", "root");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/base_1k_4.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/base", std::move(element)))
      return nullptr;
  }

  // Element -> PassiveJoint
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI);
    frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);

    auto tf = geometry::Transform(frame, "joint/lid", "root");
    auto joint = KDL::Joint(KDL::Joint::RotY);
    std::map<std::string, double> position_map{
      { "close", 0.0 }, { "open", -M_PI_2 - 0.174533 },  // -100 degrees
    };

    auto element = std::make_unique<elements::PassiveJoint>(tf, joint, position_map);

    if (!object->addElement("joint/lid", std::move(element)))
      return nullptr;
  }

  // Element -> Mesh
  {
    auto joint = object->getElement<elements::PassiveJoint>("joint/lid");
    if (!joint)
      return nullptr;

    KDL::Frame frame = joint->tf().frame().Inverse();
    // frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI_2);
    // frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);
    // frame = frame.Inverse();

    auto tf = geometry::Transform(frame, "mesh/lid", "joint/lid");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/lid_25k.stl";
    // std::string url = "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/bb12.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/lid", std::move(element)))
      return nullptr;
  }

  // Element -> PassiveJoint
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    frame.p = KDL::Vector(0.08556154884, 0.0, -0.0015419616);

    auto tf = geometry::Transform(frame, "joint/handle", "joint/lid");
    auto joint = KDL::Joint(KDL::Joint::RotY);
    std::map<std::string, double> position_map{
      { "close", 0.0 },
      { "open", -M_PI_4 },
    };

    auto element = std::make_unique<elements::PassiveJoint>(tf, joint, position_map);

    if (!object->addElement("joint/handle", std::move(element)))
      return nullptr;
  }

  // Element -> Mesh
  {
    auto joint_lid = object->getElement<elements::PassiveJoint>("joint/lid");
    if (!joint_lid)
      return nullptr;
    auto joint_handle = object->getElement<elements::PassiveJoint>("joint/handle");
    if (!joint_handle)
      return nullptr;

    KDL::Frame mesh_origin;
    // mesh_origin.M = KDL::Rotation::RPY(0.0, 0.0, 0.0);
    // mesh_origin.p = KDL::Vector(0.08455783108, 0.0, 0.21113268516);

    KDL::Frame frame = joint_handle->tf().frame().Inverse() * joint_lid->tf().frame().Inverse() * mesh_origin;
    // frame.M = KDL::Rotation::RPY(0.0, 0.0, M_PI_2);
    // frame.p = KDL::Vector(0.17011937992, 0.0, 0.21267464676);
    // frame = frame.Inverse();

    auto tf = geometry::Transform(frame, "mesh/handle", "joint/handle");
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/handle_22k.stl";
    // std::string url = "package://mimik_description/meshes/biorad/arched_pcr_lid_96_well/collision/bb12.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh/handle", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.08436, 0.0, 0.16794261249);

    auto tf = geometry::Transform(frame, "insert/pcr/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement("insert/pcr/from", std::move(element)))
      return nullptr;
  }

  if (!addTouchscreenElements(object))
    return nullptr;

  object->init();

  if (state == ThermocyclerState::OPEN)
  {
    object->updateJointPosition("joint/lid", "open");
    object->updateJointPosition("joint/handle", "open");
  }

  return object;
}

bool addTouchscreenElements(sodf::ObjectPtr& object)
{
  // Element -> Touchscreen
  {
    sodf::behavior::StateNodeMap node_map;

    // State HOME
    {
      sodf::behavior::StateNode node(HMIStates::home);
      node.addActionTransition(HMIActions::incubate, HMIStates::incubate);
      node.addActionTransition(HMIActions::saved_protocols, HMIStates::saved_protocols);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Incubate
    {
      sodf::behavior::StateNode node(HMIStates::incubate);
      node.addActionTransition(HMIActions::bloc_temperature, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::hold_time, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::lid_time, HMIStates::incubate_lid_time_keyboard);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Incubate Bloc Temperature Keyboard
    {
      sodf::behavior::StateNode node(HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::zero, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::one, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::two, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::three, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::four, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::five, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::six, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::seven, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::eight, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::nine, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::dot, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::incubate);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Incubate Hold Time Keyboard
    {
      sodf::behavior::StateNode node(HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::zero, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::one, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::two, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::three, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::four, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::five, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::six, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::seven, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::eight, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::nine, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::dot, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::incubate);

      node_map.emplace(node.state(), std::move(node));
    }

    sodf::behavior::StateManager sm(std::move(node_map), actionFromStringCallback, stateFromStringCallback);

    KDL::Frame frame;
    frame.M = KDL::Rotation::Quaternion(0, 0.4146932, 0, 0.9099613);
    frame.p = KDL::Vector(-0.10357994592, 0, 0.1385657087);

    auto tf = geometry::Transform(frame, "touchscreen/center", "root");

    std::cout << "ok" << std::endl;

    auto element =
        std::make_unique<elements::Touchscreen>(tf,                                                                 //
                                                0.1178,                                                             //
                                                0.089,                                                              //
                                                HMIStates::home,                                                    //
                                                std::move(sm),                                                      //
                                                static_cast<ElementID (*)(behavior::Action)>(hmiActionToElement));  //

    std::cout << "rolf" << std::endl;

    if (!object->addElement("touchscreen/center", std::move(element)))
      return false;
  }

  // Element Button
  if (!createHMIButtons(object))
    return false;

  return true;
}  // namespace task_builder

}  // namespace task_builder
}  // namespace mimik
