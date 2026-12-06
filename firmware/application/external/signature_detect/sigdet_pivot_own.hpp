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

#ifndef __SIGDET_PIVOT_OWN_H__
#define __SIGDET_PIVOT_OWN_H__

/* "Open in app" into the apps built in next to Signature Detect on the
 * rfi-hunt branch: RFI Hunt and the GPS app (sigdet_pivot_app.hpp includes
 * this file when it exists; on the signature-detect branch alone it does not,
 * and those targets are not offered).
 *   RFI Hunt  nav.replace<RfiHuntView>(), then set_target(f, bw): the
 *             detection's frequency and the narrowest of RFI Hunt's four
 *             bandwidths (890k 220k 55k 14k) that holds its width (as
 *             Signature Detect's own Fox Hunt picks it). RFI Hunt saves both
 *             in rx_rfi_hunt.ini when it closes (rx_frequency, bw), as when
 *             the user tunes it.
 *   GPS       nav.replace<GpsView>(): L1, its own settings. */

#include "ui_navigation.hpp"

#if FLASH_TIER >= 2
#include "external/gps/ui_gps.hpp"
#include "external/rfi_hunt/ui_rfi_hunt.hpp"
#endif

#include "sigdet_open.hpp"
#include "sigdet_track.hpp"

namespace sigdet {

inline uint32_t pivot_own_available() {
#if FLASH_TIER >= 2
    return open_bit(OpenApp::RfiHunt) | open_bit(OpenApp::Gps);
#else
    return 0;
#endif
}

/* Starts RFI Hunt or GPS in place of the view on top of nav. */
inline bool pivot_own_launch(ui::NavigationView& nav, OpenApp a, uint64_t f_hz, uint16_t bw_khz) {
#if FLASH_TIER >= 2
    if (a == OpenApp::RfiHunt) {
        auto* v = nav.replace<ui::external_app::rfi_hunt::RfiHuntView>();
        if (f_hz) v->set_target(static_cast<rf::Frequency>(f_hz), static_cast<uint8_t>(ui::external_app::signature_detect::track_bw_for(bw_khz ? bw_khz : 40)));
        return true;
    }
    if (a == OpenApp::Gps) {
        nav.replace<ui::external_app::gps::GpsView>();
        return true;
    }
#else
    (void)a;
    (void)f_hz;
    (void)bw_khz;
#endif
    nav.pop();
    return false;
}

}  // namespace sigdet

#endif /*__SIGDET_PIVOT_OWN_H__*/
