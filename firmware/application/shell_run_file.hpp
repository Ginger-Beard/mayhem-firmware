/*
 * Copyright (C) 2026 PortaPack Mayhem contributors
 *
 * This file is part of PortaPack.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

/* Script runner: runs a text file of USB shell commands on the device, with
 * no USB attached, and writes what each one printed to a result file.
 *
 * A script is a .TXT file in /SCRIPTS, started from the File Manager (select
 * it) or with the shell's "run" command. A countdown comes first (any key
 * aborts); the run starts at the home screen, ends there, and says on screen
 * that it finished and where the result is: /SCRIPTS/RESULTS/<NAME>_nnnn.TXT
 * (nnnn from 0000).
 *
 * One command per line, as typed at the shell (at most 63 characters and 6
 * arguments); '#' starts a comment (copied to the result). Only these shell
 * commands run from a file: appstart (RX apps only), button (not the DFU
 * key), touch, keyboard, setfreq, screenshot, ui_tree, accessibility_readall,
 * accessibility_readcurr, rtcget. Anything else is refused and the run goes
 * on. Nothing that transmits, flashes, writes /SETTINGS or deletes a file can
 * run. The runner's own steps:
 *   sleep <s>                 wait (no screen or SD activity), decimals allowed
 *   wait <s> <text>           until a visible widget's text (or the title) holds <text>
 *   tap <text>                touch the visible widget whose text is <text>
 *   check on|off <label>      set the checkbox <label>
 *   set <x> <y> <value>       touch (x, y), turn the wheel until the field shows <value>
 *   read <type>               the text of every visible widget of that type
 *   home                      back to the home screen (ends a failed block)
 *   stat                      uptime, heap, loads, the runner's free stack, battery
 *                             (and the MAX17055's VCell, Current, AvgCurrent, RepSOC,
 *                             Temp when the H4M has one), time
 *   note <text>               a line in the result
 * Key presses (button, touch, keyboard, tap, check, set) are refused while
 * the home screen is up. A failed appstart / wait / tap / check / set skips the
 * lines up to the next "home". Any key pressed on the device (or a "button"
 * sent from the USB shell) aborts the run. appstart, home, screenshot, the
 * end's message and all of the runner's SD card work (the script read ahead
 * in 128 byte pieces, the result written after every line) run on the UI
 * thread (EventDispatcher::run_on_ui), between event handlers, so they never
 * overlap an app's own file calls; the result is also written while the
 * runner holds the UI thread parked (read, ui_tree). #end counts failed
 * result writes (werr=). The runner's own stack is measured after every
 * line and a run that reaches its guard zone stops ("Stopped (stack)"). */

#ifndef __SHELL_RUN_FILE_H__
#define __SHELL_RUN_FILE_H__

#include "ch.h"
#include "hal.h"

#include "ui_navigation.hpp"
#include "ui_widget.hpp"
#include "file.hpp"

namespace shell_run {

enum State : uint8_t {
    IDLE,
    COUNTDOWN,
    RUNNING,
    DONE,
};

/* The shell's "run" command: no arguments prints the state, "stop" aborts,
 * a path (and countdown seconds, 3..60) opens the countdown. */
void shell_command(BaseSequentialStream* chp, int argc, char* argv[]);

/* The countdown view for a script (from the File Manager or the shell). */
void open(ui::NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s);

}  // namespace shell_run

namespace ui {

class ScriptRunView : public View {
   public:
    ScriptRunView(NavigationView& nav, const std::filesystem::path& script, uint8_t countdown_s);
    ~ScriptRunView();

    std::string title() const override { return "Script"; };
    void focus() override;
    bool on_key(const KeyEvent key) override;

   private:
    NavigationView& nav_;
    std::filesystem::path script_;
    uint8_t left_;
    SignalToken tick_token_{};

    Text text_name_{{UI_POS_X(0), UI_POS_Y(1), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, ""};
    Text text_count_{{UI_POS_X(0), UI_POS_Y(3), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, ""};
    Text text_hint1_{{UI_POS_X(0), UI_POS_Y(5), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, "Put the device down."};
    Text text_hint2_{{UI_POS_X(0), UI_POS_Y(6), UI_POS_MAXWIDTH, UI_POS_HEIGHT(1)}, "Any key aborts the run."};
    Button button_cancel_{{UI_POS_X_CENTER(10), UI_POS_Y(9), UI_POS_WIDTH(10), UI_POS_HEIGHT(2)}, "Cancel"};

    void tick();
};

}  // namespace ui

#endif /*__SHELL_RUN_FILE_H__*/
