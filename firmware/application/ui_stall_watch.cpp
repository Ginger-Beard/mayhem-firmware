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

#include "ui_stall_watch.h"

#if defined(UIW_ON)

#include <ch.h>

uiw_state_t uiw{};

namespace {

const char* const kNames[UIW_COUNT] = {
    "-", "APPQ", "LOCQ", "RTC", "USBX", "USB", "SHELL", "SHPARK", "KEYS", "FRAME", "INPUT", "USBQF",
    "BBSEND", "BBSTOP", "BBRUN", "?15", "SWEEP", "DWELL", "PHASE", "VFY0", "VFY1", "MEAS0", "MEAS1",
    "RCONF", "RMATCH", "RSYNC", "LOG", "LOGTK", "CLASS", "GW", "IMG", "MSG"};

/* The UI thread (uiw_start); until it is known every site call does nothing. Only compared with
 * currp: never dereferenced. */
Thread* g_ui = nullptr;

/* this turn's longest stay: the deepest site that took most of it (an outer site replaces an inner one only
 * when it took a quarter more) */
uint32_t g_loop_t = 0;
uint32_t g_turn_d = 0;
uint8_t g_turn_site = UIW_NONE;

void stay(uint8_t site, systime_t t0) {
    const uint32_t d = chTimeNow() - t0;
    if (site < UIW_COUNT && d > uiw.max_ms[site]) uiw.max_ms[site] = d > 65535 ? 65535 : static_cast<uint16_t>(d);
}

}  // namespace

/* Everything below: plain loads and stores, chThdSelf() (currp) and chTimeNow() (vtlist.vt_systime)
 * are macros that read a variable; no kernel call, no lock state needed or changed. */
extern "C" {

void uiw_push(uint8_t site) {
    if (!g_ui || chThdSelf() != g_ui) return;
    const systime_t now = chTimeNow();
    const uint8_t d = uiw.depth;
    if (d < UIW_DEPTH) {
        uiw.stk[d] = site;
        uiw.stk_t[d] = now;
    }
    if (d < 255) uiw.depth = d + 1;
    const uint8_t i = uiw.ring_i % UIW_RING;
    uiw.ring[i] = site;
    uiw.ring_t[i] = now;
    uiw.ring_i = (i + 1) % UIW_RING;
}

void uiw_pop(void) {
    if (!g_ui || chThdSelf() != g_ui || !uiw.depth) return;
    const uint8_t d = uiw.depth - 1;
    if (d < UIW_DEPTH) {
        const uint8_t site = uiw.stk[d];
        const uint32_t t = chTimeNow() - uiw.stk_t[d];
        stay(site, uiw.stk_t[d]);
        if (t > g_turn_d + g_turn_d / 4) {
            g_turn_d = t;
            g_turn_site = site;
        }
    }
    uiw.depth = d;
}

void uiw_loop(void) {
    /* the time since the last turn (the wait for events included: a frame comes every ~16 ms) */
    const uint32_t now = chTimeNow();
    if (uiw.loops && now - g_loop_t > uiw.max_gap_ms) {
        uiw.max_gap_ms = now - g_loop_t;
        uiw.max_gap_site = g_turn_site;
    }
    g_loop_t = now;
    g_turn_d = 0;
    g_turn_site = UIW_NONE;
    uiw.loops++;
    uiw.depth = 0; /* every site of the last turn has been left */
}

void uiw_start(void) {
    if (!g_ui) g_ui = chThdSelf();
}

const char* uiw_site_name(uint8_t site) {
    return site < UIW_COUNT ? kNames[site] : "?";
}

void uiw_bb_sent(uint16_t id, uint32_t spins, uint32_t limit) {
    if (spins > uiw.bb_max_spins) {
        uiw.bb_max_spins = spins;
        uiw.bb_max_id = id;
    }
    if (spins >= limit / 16) uiw.bb_slow++;
}

}  // extern "C"

#endif /* UIW_ON */
