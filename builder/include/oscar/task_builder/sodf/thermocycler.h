#pragma once

#include <sodf/object.h>
#include <enum.h>

namespace oscar {
namespace task_builder {

enum class ThermocyclerState : bool
{
  OPEN,
  CLOSED
};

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

sodf::ObjectPtr createBioradThermocyclerT100(const sodf::ObjectID& id, const sodf::geometry::Transform& tf,
                                             ThermocyclerState = ThermocyclerState::CLOSED);

sodf::ObjectPtr createBioradThermocyclerT100Adapter(const sodf::ObjectID& id, const sodf::geometry::Transform& tf);

}  // namespace task_builder
}  // namespace oscar
