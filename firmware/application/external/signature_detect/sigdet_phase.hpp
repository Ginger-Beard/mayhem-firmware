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

/* The dwell cycle's choice of the next phase (SignatureDetectView::
 * next_phase()): BLE -> (Wi-Fi, when due) -> Z-Wave -> pattern -> sweep ->
 * BLE ..., skipping what is off; a DroneID dwell cuts in when due. Pure (host
 * tested); the caller starts the dwell. */

#ifndef __SIGDET_PHASE_HPP__
#define __SIGDET_PHASE_HPP__

#include <cstdint>

namespace ui::external_app::signature_detect {

enum class PhasePick : uint8_t {
    BLE,
    PAT,
    SWEEP, /* a sweep dwell or, in a scan class, a scan window (or its hum check) */
    WIFI,
    DID,
    ZW,
};

/* The phase the cycle comes from (after a DroneID dwell: the one before it). */
enum class PhaseFrom : uint8_t {
    Ble,
    Wifi,
    Zw,
    Pat,
    Other, /* a sweep, scan window, hum dwell, the track view's pause, the start */
};

struct PhaseOn {
    bool did_due;  /* a DroneID dwell is due */
    bool wifi_due; /* a Wi-Fi dwell is due after this BLE dwell */
    bool ble, pat, sweeps, wifi, zw;
};

/* Something other than a sweep (when sweeps are off, or the sweep's memory
 * is not there): BLE needs nothing, so it is the last resort. */
constexpr PhasePick phase_no_sweep(const PhaseOn& on) {
    return on.ble ? PhasePick::BLE : (on.wifi ? PhasePick::WIFI : (on.zw ? PhasePick::ZW : (on.pat ? PhasePick::PAT : PhasePick::BLE)));
}

/* Never SWEEP while on.sweeps is false: a class whose only receivers are
 * bands fell back to a sweep with sweeps off (while a map had the RF paused)
 * and the sweep's memory was freed under it (2026-12-04: Hard Fault in
 * Sweep::on_frame, DECT class, Setup > On map). */
constexpr PhasePick phase_pick(PhaseFrom from, const PhaseOn& on) {
    using P = PhasePick;
    P next = P::BLE;
    if (on.did_due)
        next = P::DID;
    else if (from == PhaseFrom::Ble)
        next = on.wifi_due ? P::WIFI : (on.zw ? P::ZW : (on.pat ? P::PAT : (on.sweeps ? P::SWEEP : P::BLE)));
    else if (from == PhaseFrom::Wifi)
        next = on.zw ? P::ZW : (on.pat ? P::PAT : (on.sweeps ? P::SWEEP : (on.ble || !on.wifi ? P::BLE : P::WIFI)));
    else if (from == PhaseFrom::Zw)
        next = on.pat ? P::PAT : (on.sweeps ? P::SWEEP : (on.ble ? P::BLE : (on.wifi ? P::WIFI : P::ZW)));
    else if (from == PhaseFrom::Pat)
        next = on.sweeps ? P::SWEEP : (on.ble ? P::BLE : (on.wifi ? P::WIFI : (on.zw ? P::ZW : P::PAT)));
    else
        next = on.ble ? P::BLE : (on.wifi ? P::WIFI : (on.zw ? P::ZW : (on.pat ? P::PAT : P::SWEEP)));
    /* nothing else left on: BLE after all */
    if (next == P::BLE && !on.ble) next = on.wifi ? P::WIFI : (on.zw ? P::ZW : (on.pat ? P::PAT : P::BLE));
    /* a receiver switched off meanwhile (a class change) is not taken again */
    if ((next == P::ZW && !on.zw) || (next == P::PAT && !on.pat) || (next == P::SWEEP && !on.sweeps)) next = phase_no_sweep(on);
    return next;
}

} /* namespace ui::external_app::signature_detect */

#endif /*__SIGDET_PHASE_HPP__*/
