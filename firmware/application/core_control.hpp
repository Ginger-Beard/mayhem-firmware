/*
 * Copyright (C) 2015 Jared Boone, ShareBrained Technology, Inc.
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

#ifndef __CORE_CONTROL_H__
#define __CORE_CONTROL_H__

#include <cstddef>

#include "memory_map.hpp"
#include "spi_image.hpp"

bool m4_init(const portapack::spi_flash::image_tag_t image_tag, const portapack::memory::region_t to, const bool full_reset);
void m4_init_prepared(const uint32_t m4_code, const bool full_reset);

// Registers how to re-copy the external app's bundled baseband into m4_code (marks it as loaded).
void m4_set_bundled_reloader(bool (*reload)());
// Re-copies the bundled baseband only if another image has overwritten it since.
void m4_restore_bundled();
void m4_request_shutdown();
#ifdef PRALINE
/* m4_code lent as scratch with no image running (the FPGA gateware loader): the
 * image that was there, an external app's bundled baseband included, is gone. */
uint8_t* m4_code_lend();
#endif

/* Baseband image loads and stops since boot (the shell's bbinfo in test builds). */
struct M4LoadStats {
    uint32_t loads;         /* M4 resets into an image (m4_init, m4_init_prepared) */
    uint32_t stale_locks;   /* ... that found the application queue's write lock owned (and freed it) */
    uint32_t stops;         /* baseband::shutdown() of a running image */
    uint32_t late_stops;    /* ... whose image took longer than the 20 ms the M0 used to allow */
    uint32_t stop_timeouts; /* ... that never reported its exit (loaded over regardless) */
    uint32_t max_stop_ms;   /* the longest stop that did report */
    uint32_t gw_reloads;    /* HackRF Pro: gateware loads after boot (radio::reload_gateware) */
    uint32_t gw_fails;      /* ... whose FPGA did not report CDONE */
    uint32_t gw_last_ms;    /* ... the last one's duration */
};
M4LoadStats& m4_load_stats();
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
/* Test builds: false loads images as before this fix (the queue's lock left as found). */
extern bool m4_reinit_queue;
#endif

void m0_halt();

#endif /*__CORE_CONTROL_H__*/
