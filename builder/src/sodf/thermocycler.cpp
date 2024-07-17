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

namespace {
// Buttons were taking relative to the leftmost and downmost sides
constexpr double HMI_HALF_WIDTH = 0.1176 / 2.0;
constexpr double HMI_HALF_HEIGHT = 0.08888 / 2.0;

}  // namespace

BETTER_ENUM(HMIStates,                           //
            int,                                 //
            home = 0,                            //
            incubate,                            //
            saved_protocols,                     //
            incubate_bloc_temperature_keyboard,  //
            incubate_hold_time_keyboard,         //
            incubate_lid_temperature_keyboard,   //
            run,                                 //
            run_cancelled,                       //
            popup_before_canceling_run,          //
            popup_set_run_volume,                //
            popup_set_run_volume_keyboard        //
);

BETTER_ENUM(HMIActions,
            int,  //
            // home
            incubate = HMIStates::_size(),  //
            saved_protocols,                //

            // Bottom UI
            home,        //
            view_clock,  //
            pause,       //
            skip_step,   //
            run,         //
            cancel_run,  //

            // popup
            yes,  //
            no,   //

            // Saved Protocols
            folder_options,  //
            file_options,    //
            edit,            //
            folder_up,       //
            folder_down,     //
            recent_folders,  //
            main_folder,     //
            folder_1,        // same as recent_folders
            folder_2,        // same as main_folder
            folder_3,        //
            folder_4,        //
            folder_5,        //

            file_up,    //
            file_down,  //
            file_1,     //
            file_2,     //
            file_3,     //
            file_4,     //
            file_5,     //

            // General Numeric Keyboard
            zero,       //
            one,        //
            two,        //
            three,      //
            four,       //
            five,       //
            six,        //
            seven,      //
            eight,      //
            nine,       //
            dot,        //
            infinity,   //
            backspace,  //
            off,        //
            ok,         //
            cancel,     //

            // Popup
            volume,
            ok_popup,      //
            cancel_popup,  //

            // Incubate
            bloc_temperature,  //
            hold_time,         //
            lid_temperature);  //

behavior::Action actionFromStringCallback(const std::string& action_string)
{
  try
  {
    auto action = HMIActions::_from_string(action_string.c_str());
    return action._to_integral();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("invalid argument '" + action_string + "'");
  }
}

behavior::State stateFromStringCallback(const std::string& state_string)
{
  try
  {
    auto state = HMIStates::_from_string(state_string.c_str());

    return state._to_integral();
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("invalid argument '" + state_string + "'");
  }
}

ElementID hmiActionToElement(behavior::Action integral)
{
  HMIActions action = HMIActions::_from_integral(integral);

  const std::string tag = "button/";
  return tag + action._to_string();
}

bool createHMIButtons(sodf::ObjectPtr& object)
{
  for (HMIActions action : HMIActions::_values())
  {
    auto button_element = hmiActionToElement(action._to_integral());

    KDL::Frame frame;

    switch (action)
    {
      // home state
      case HMIActions::incubate:
        frame.p = KDL::Vector(0, -0.01425, -0.0026);
        break;
      case HMIActions::saved_protocols:
        frame.p = KDL::Vector(0, 0.01325, -0.0026);
        break;

      // bottom tab
      case HMIActions::home:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.013, 0.0065 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::view_clock:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0365, 0.0065 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::pause:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0595, 0.0065 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::skip_step:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0825, 0.0065 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::run:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.1055, 0.0065 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::cancel_run:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.1055, 0.0065 - HMI_HALF_HEIGHT);
        break;

        // popup
      case HMIActions::yes:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.048, 0.0335 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::no:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.071, 0.0335 - HMI_HALF_HEIGHT);
        break;

        // virtual keyboard
      case HMIActions::zero:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.059, 0.0245 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::one:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.047, 0.0605 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::two:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.059, 0.0605 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::three:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.071, 0.0605 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::four:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.047, 0.0485 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::five:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.059, 0.0485 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::six:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.071, 0.0485 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::seven:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.077, 0.0365 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::eight:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.059, 0.0365 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::nine:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.071, 0.0365 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::dot:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.047, 0.0245 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::backspace:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.071, 0.0245 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::infinity:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.047, 0.0245 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::off:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.047, 0.0245 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::ok:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0475, 0.0125 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::cancel:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.0125 - HMI_HALF_HEIGHT);
        break;

      // incubate state
      case HMIActions::bloc_temperature:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0755, 0.056 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::hold_time:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0755, 0.0455 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::lid_temperature:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0755, 0.035 - HMI_HALF_HEIGHT);
        break;

      // popup saved protocols run
      case HMIActions::volume:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.065, 0.0445 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::ok_popup:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0475, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::cancel_popup:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;

      // saved protocols
      case HMIActions::folder_options:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.065, 0.0445 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_options:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0475, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::edit:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_up:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_down:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::recent_folders:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::main_folder:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0225, 0.0575 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_1:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_2:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_3:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_4:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::folder_5:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;

      case HMIActions::file_up:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_down:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_1:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0605, 0.067 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_2:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_3:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_4:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
        break;
      case HMIActions::file_5:
        frame.p = KDL::Vector(0, HMI_HALF_WIDTH - 0.0715, 0.03 - HMI_HALF_HEIGHT);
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
    std::string url = "package://mimik_description/meshes/biorad/thermocycler_t100/collision/base_161k.stl";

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
      node.addActionTransition(HMIActions::lid_temperature, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::run, HMIStates::run);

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
      node.addActionTransition(HMIActions::backspace, HMIStates::incubate_bloc_temperature_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::incubate);
      node.addActionTransition(HMIActions::cancel, HMIStates::incubate);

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
      node.addActionTransition(HMIActions::infinity, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::backspace, HMIStates::incubate_hold_time_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::incubate);
      node.addActionTransition(HMIActions::cancel, HMIStates::incubate);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Incubate Lid Temperature Keyboard
    {
      sodf::behavior::StateNode node(HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::zero, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::one, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::two, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::three, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::four, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::five, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::six, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::seven, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::eight, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::nine, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::off, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::backspace, HMIStates::incubate_lid_temperature_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::incubate);
      node.addActionTransition(HMIActions::cancel, HMIStates::incubate);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Run
    {
      sodf::behavior::StateNode node(HMIStates::run);
      node.addActionTransition(HMIActions::cancel_run, HMIStates::popup_before_canceling_run);

      node_map.emplace(node.state(), std::move(node));
    }

    // Popup Before cancelling run
    {
      sodf::behavior::StateNode node(HMIStates::popup_before_canceling_run);
      node.addActionTransition(HMIActions::yes, HMIStates::run_cancelled);
      node.addActionTransition(HMIActions::no, HMIStates::popup_before_canceling_run);

      node_map.emplace(node.state(), std::move(node));
    }

    // Cancelled Run
    {
      sodf::behavior::StateNode node(HMIStates::run_cancelled);
      node.addActionTransition(HMIActions::home, HMIStates::home);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Saved protocols
    {
      sodf::behavior::StateNode node(HMIStates::saved_protocols);
      node.addActionTransition(HMIActions::home, HMIStates::home);
      node.addActionTransition(HMIActions::main_folder, HMIStates::saved_protocols);
      node.addActionTransition(HMIActions::file_1, HMIStates::saved_protocols);
      node.addActionTransition(HMIActions::run, HMIStates::popup_set_run_volume);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Poprun set run volume
    {
      sodf::behavior::StateNode node(HMIStates::popup_set_run_volume);
      node.addActionTransition(HMIActions::volume, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::ok_popup, HMIStates::run);
      node.addActionTransition(HMIActions::cancel_popup, HMIStates::saved_protocols);
      node.addActionTransition(HMIActions::run, HMIStates::popup_set_run_volume);

      node_map.emplace(node.state(), std::move(node));
    }

    // State Poprun set run volume keyboard
    {
      sodf::behavior::StateNode node(HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::zero, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::one, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::two, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::three, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::four, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::five, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::six, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::seven, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::eight, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::nine, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::backspace, HMIStates::popup_set_run_volume_keyboard);
      node.addActionTransition(HMIActions::ok, HMIStates::popup_set_run_volume);
      node.addActionTransition(HMIActions::cancel, HMIStates::saved_protocols);

      node_map.emplace(node.state(), std::move(node));
    }

    sodf::behavior::StateManager sm(std::move(node_map), actionFromStringCallback, stateFromStringCallback);

    KDL::Frame frame;
    frame.M = KDL::Rotation::Quaternion(0, 0.4146932, 0, 0.9099613);
    frame.p = KDL::Vector(-0.10357994592, 0, 0.1385657087);

    auto tf = geometry::Transform(frame, "touchscreen/center", "root");
    auto element =
        std::make_unique<elements::Touchscreen>(tf,                                                                 //
                                                0.1178,                                                             //
                                                0.089,                                                              //
                                                HMIStates::home,                                                    //
                                                std::move(sm),                                                      //
                                                static_cast<ElementID (*)(behavior::Action)>(hmiActionToElement));  //

    if (!object->addElement("touchscreen/center", std::move(element)))
      return false;
  }

  // Element Button
  if (!createHMIButtons(object))
    return false;

  return true;
}  // namespace task_builder

sodf::ObjectPtr createBioradThermocyclerT100Adapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf)
{
  auto object = std::make_shared<sodf::Object>(id, tf);

  // Element -> Mesh
  {
    KDL::Frame frame;

    auto tf = geometry::Transform(frame, "mesh", "root");
    std::string url = "package://mimik_description/meshes/mimik/biorad_t100_adapter/collision/bb12.stl";

    auto element = std::make_unique<elements::Mesh>(tf, url);

    if (!object->addElement("mesh", std::move(element)))
      return nullptr;
  }

  // Element -> Insertion
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0, 0.0, 0.0);

    auto tf = geometry::Transform(frame, "insert/thermocycler/from", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0125);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit1
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0508, -0.024, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit1/to", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit2
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(-0.0508, -0.024, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit2/to", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit3
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0268, 0.0508, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit3/to", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  // Element -> Insertion Fit4
  {
    KDL::Frame frame;
    frame.M = KDL::Rotation::RPY(0.0, M_PI_2, 0.0);
    frame.p = KDL::Vector(0.0268, -0.0508, 0.0);

    auto tf = geometry::Transform(frame, "insert/fit4/to", "root");

    auto element = std::make_unique<elements::Insertion>(tf, 0.0);

    if (!object->addElement(tf.frameId(), std::move(element)))
      return nullptr;
  }

  return object;
}

}  // namespace task_builder
}  // namespace mimik
