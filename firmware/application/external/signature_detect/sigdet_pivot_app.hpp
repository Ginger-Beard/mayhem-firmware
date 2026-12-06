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

#ifndef __SIGDET_PIVOT_APP_H__
#define __SIGDET_PIVOT_APP_H__

/* Firmware side of "open in app" (Signature Detect): which decoder apps this
 * build can start, and starting one in place of the calling app. The choice
 * of app is in common/sigdet_open.hpp (host tested); Audio (Listen) and
 * Capture are started by Signature Detect itself (sigdet_listen_app.hpp, its
 * capture view).
 *
 * How each app is started (all receive only):
 *   built in   POCSAG, Weather, Radiosonde, SubGhzD, BLE Rx; on builds with
 *              FLASH_TIER >= 1 ADS-B, AIS, APRS: nav.replace<View>()
 *   .ppma      ACARS (acars_rx), TPMS (tpmsrx), ERT (ert), Morse Radio
 *              (morse_radio: the receiver; its transmitters morseradiotx /
 *              morse_tx are never named here): the caller's view
 *              goes first (its baseband must be stopped: the .ppma's code and
 *              image load into the M4's RAM), then the loader; offered only
 *              when the file is on the card for this firmware build (the
 *              menu's own version check)
 *   own apps   RFI Hunt and the GPS app, where sigdet_pivot_own.hpp exists
 *              (the rfi-hunt branch); else not offered
 * The frequency (sigdet::open_hz) reaches apps without a way to take one at
 * construction as the shell's "setfreq" does: a FreqChangeCommandMessage,
 * handled by the new app on the next event loop (POCSAG, Weather, Radiosonde,
 * SubGhzD, ERT, APRS: APRS switches its region to MAN with that frequency,
 * saved in rx_aprs.ini). Apps with a fixed frequency or a channel list open
 * on their own (ADS-B, AIS, TPMS, BLE Rx; ACARS has no way in). Morse Radio
 * has neither a frequency message nor a way in at construction: it reads
 * rx_frequency and its mode (cwmode) from /SETTINGS/rx_morse_radio.ini, so
 * that file is written first (pivot_morse_settings), as Morse Radio itself
 * writes it when it closes.
 *
 * The way back: set_way_back() on the app's view (NavigationView on_pop).
 * Back from it runs `back`; Home does not (NavigationView::home() pops without
 * showing the views below). `gone` (optional) runs on both, once the app's
 * view is destroyed. */

#include <cstring>
#include <functional>
#include <new>

#include "app_settings.hpp"
#include "ch.h"
#include "event_m0.hpp"
#include "receiver_model.hpp"
#include "external_app.hpp"
#include "file.hpp"
#include "file_path.hpp"
#include "message.hpp"
#include "ui_external_items_menu_loader.hpp"
#include "ui_navigation.hpp"

#include "ble_rx_app.hpp"
#include "pocsag_app.hpp"
#include "ui_sonde.hpp"
#include "ui_subghzd.hpp"
#include "ui_weatherstation.hpp"
#if FLASH_TIER >= 1
#include "external/adsbrx/ui_adsb_rx.hpp"
#include "external/ais_rx/ais_app.hpp"
#include "external/aprs_rx/ui_aprs_rx.hpp"
#endif

#include "sigdet_open.hpp"

/* RFI Hunt and the GPS app (rfi-hunt branch): sigdet_pivot_own.hpp defines
 * pivot_own_available() and pivot_own_launch(). */
#if __has_include("sigdet_pivot_own.hpp")
#include "sigdet_pivot_own.hpp"
#define SIGDET_PIVOT_OWN 1
#else
#define SIGDET_PIVOT_OWN 0
#endif

namespace sigdet {

/* The view on top of nav (the app just started): Back from it runs back;
 * Home from it does not. */
inline void set_way_back(ui::NavigationView& nav, std::function<void(ui::NavigationView&)> back, void (*gone)() = nullptr) {
    if (!back) return;
    nav.set_on_pop([&nav, back, gone]() {
        if (gone) gone(); /* the app has gone (Back or Home): its settings are saved */
        if (!nav.children().empty()) back(nav);
    });
}

/* The .ppma file name of an app started from the card, nullptr: built in. */
inline const char* pivot_ppma(OpenApp a) {
    switch (a) {
        case OpenApp::Acars:
            return "acars_rx";
        case OpenApp::Tpms:
            return "tpmsrx";
        case OpenApp::Ert:
            return "ert";
        case OpenApp::Morse:
            return "morse_radio";
        default:
            return nullptr;
    }
}

/* /APPS/<name>.ppma is there and was built with this firmware (the menu's
 * test: app_version == VERSION_MD5). Reads the card: UI context. The File
 * from the heap (not the stack), freed at once. */
inline bool pivot_ppma_ok(const char* name) {
    struct Work {
        File file{};
        application_information_t info{};
    };
    void* const mem = chHeapAlloc(nullptr, sizeof(Work));
    if (!mem) return false;
    Work* w = new (mem) Work{};
    bool ok = false;
    const std::filesystem::path p = apps_dir / std::filesystem::path{std::string{name} + ".ppma"};
    if (!w->file.open(p).is_valid()) {
        const auto r = w->file.read(&w->info, sizeof(w->info));
        ok = r && r.value() == sizeof(w->info) && w->info.app_version == VERSION_MD5 && w->info.header_version >= MIN_HEADER_VERSION_FOR_CHECKSUM;
    }
    w->~Work();
    chHeapFree(mem);
    return ok;
}

/* Apps of this build that need no card file, as open_bit()s. Audio and
 * Capture are the caller's (it knows whether the detection has a
 * frequency). */
inline uint32_t pivot_builtin_mask() {
    uint32_t m = open_bit(OpenApp::Pocsag) | open_bit(OpenApp::Weather) | open_bit(OpenApp::Sonde) | open_bit(OpenApp::SubGhzD) | open_bit(OpenApp::BleRx);
#if FLASH_TIER >= 1
    m |= open_bit(OpenApp::Adsb) | open_bit(OpenApp::Ais) | open_bit(OpenApp::Aprs);
#endif
#if SIGDET_PIVOT_OWN
    m |= pivot_own_available();
#endif
    return m;
}

/* Morse Radio's own settings file, through its own binding set (the RX keys
 * and cwmode, as MorseRadioView declares them: nothing in the file is lost):
 * rx_frequency = dial_hz, cwmode = AM/USB. The manager loads the file (into
 * the radio model, as the app does), the frequency is set, and the manager
 * saves on leaving the scope. Only once the calling app has gone (its radio
 * off). */
inline void pivot_morse_settings(uint64_t dial_hz) {
    uint8_t mode = kOpenMorseModeUsb;
    app_settings::SettingsManager s{"rx_morse_radio"sv, app_settings::Mode::RX, {{"cwmode"sv, &mode}}};
    mode = kOpenMorseModeUsb;
    if (dial_hz) portapack::receiver_model.set_target_frequency(static_cast<rf::Frequency>(dial_hz));
}

/* a can be started now (a .ppma: its file checked). */
inline bool pivot_app_available(OpenApp a) {
    if (pivot_builtin_mask() & open_bit(a)) return true;
    const char* name = pivot_ppma(a);
    return name && pivot_ppma_ok(name);
}

/* Starts decoder app a IN PLACE OF the view on top of nav (that view is
 * destroyed by this call: the caller touches nothing of it afterwards),
 * hands it f_hz (0: none; open_hz decides), and sets the way back (`gone`:
 * set_way_back). False:
 * not started (a built-in app this build lacks, or the .ppma could not be
 * read: the caller's view is gone then too, so the caller's back runs at once
 * to bring it back). Audio and Capture are not started here. */
inline bool pivot_launch(ui::NavigationView& nav, OpenApp a, uint64_t f_hz, uint16_t bw_khz, std::function<void(ui::NavigationView&)> back, void (*gone)() = nullptr) {
    bool started = true;
    switch (a) {
        case OpenApp::Pocsag:
            nav.replace<ui::POCSAGAppView>();
            break;
        case OpenApp::Weather:
            nav.replace<ui::WeatherView>();
            break;
        case OpenApp::Sonde:
            nav.replace<ui::SondeView>();
            break;
        case OpenApp::SubGhzD:
            nav.replace<ui::SubGhzDView>();
            break;
        case OpenApp::BleRx:
            nav.replace<ui::BLERxView>();
            break;
#if FLASH_TIER >= 1
        case OpenApp::Adsb:
            nav.replace<ui::external_app::adsbrx::ADSBRxView>();
            break;
        case OpenApp::Ais:
            nav.replace<ui::external_app::ais_rx::AISAppView>();
            break;
        case OpenApp::Aprs:
            nav.replace<ui::external_app::aprs_rx::APRSRXView>();
            break;
#endif
        default: {
#if SIGDET_PIVOT_OWN
            if (pivot_own_available() & open_bit(a)) {
                started = pivot_own_launch(nav, a, f_hz, bw_khz);
                break;
            }
#endif
            const char* name = pivot_ppma(a);
            if (!name) {
                nav.pop();
                started = false;
                break;
            }
            nav.pop(); /* the caller's baseband stops before the .ppma loads into the M4's RAM */
            if (a == OpenApp::Morse) pivot_morse_settings(open_dial_hz(a, open_hz(a, f_hz, bw_khz)));
            started = ui::ExternalItemsMenuLoader::run_external_app(nav, std::string{name});
            break;
        }
    }
    if (!started) {
        if (gone) gone();
        if (back) back(nav);
        return false;
    }
    const uint64_t f = open_hz(a, f_hz, bw_khz);
    if (f && a != OpenApp::RfiHunt && a != OpenApp::Morse) {
        FreqChangeCommandMessage m{static_cast<int64_t>(f)};
        EventDispatcher::send_message(m);
    }
    set_way_back(nav, back, gone);
    return true;
}

}  // namespace sigdet

#endif /*__SIGDET_PIVOT_APP_H__*/
