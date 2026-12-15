/*
 * Copyright (C) 2015 Jared Boone, ShareBrained Technology, Inc.
 * Copyright (C) 2023 Bernd Herzog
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

#include "baseband_api.hpp"
#include "core_control.hpp"
#include "hal.h"
#include "lpc43xx_cpp.hpp"
#include "lz4.h"
#include "message.hpp"
#include "portapack_shared_memory.hpp"

#include <cstring>

using namespace lpc43xx;
using namespace portapack;

static bool (*bundled_reloader)() = nullptr;
static bool bundled_intact = false;

void m4_set_bundled_reloader(bool (*reload)()) {
    bundled_reloader = reload;
    bundled_intact = reload != nullptr;
}

#ifdef PRALINE
uint8_t* m4_code_lend() {
    bundled_intact = false;
    return reinterpret_cast<uint8_t*>(memory::map::m4_code.base());
}
#endif

static M4LoadStats load_stats{};

M4LoadStats& m4_load_stats() {
    return load_stats;
}

#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
bool m4_reinit_queue = true;

static M4StartDiag start_diag{};

M4StartDiag& m4_start_diag() {
    return start_diag;
}

/* The first len bytes of m4_code as 32-bit words, rotated at each step so that a moved word counts too. */
uint32_t m4_code_sum(uint32_t len) {
    const uint32_t* p = reinterpret_cast<const uint32_t*>(memory::map::m4_code.base());
    if (len > memory::map::m4_code.size()) len = memory::map::m4_code.size();
    const uint32_t* const e = p + len / 4;
    uint32_t s = 0;
    while (p < e) s = ((s << 1) | (s >> 31)) + *p++;
    return s;
}

/* unlz4_len, returning where its output ended (the routine leaves its destination pointer in
 * r1). Only the image's own bytes are summed: an external app with a bundled baseband runs its
 * M0 code from m4_code right after that image. */
static uint8_t* unlz4_end(const void* src, void* dst, uint32_t len) {
    register const void* r0 asm("r0") = src;
    register void* r1 asm("r1") = dst;
    register uint32_t r2 asm("r2") = len;
    asm volatile("bl unlz4_len"
                 : "+r"(r0), "+r"(r1), "+r"(r2)
                 :
                 : "r3", "r12", "lr", "memory", "cc");
    return static_cast<uint8_t*>(r1);
}

static void diag_after_load(const spi_flash::image_tag_t& tag, uint32_t len, systime_t t0) {
    auto& d = start_diag;
    d.load_ms = chTimeNow() - t0;
    d.prev_tag = d.tag;
    memcpy(&d.tag, &tag, 4);
    d.len = len;
    d.sum = m4_code_sum(len);
    d.sum_state = 0;
    for (auto& r : d.refs) {
        if (r.tag == d.tag) {
            d.sum_state = (r.sum == d.sum && r.len == d.len) ? 1 : 2;
            if (d.sum_state == 2) d.sum_bad++;
            return;
        }
        if (!r.tag) {
            r.tag = d.tag;
            r.len = d.len;
            r.sum = d.sum;
            return;
        }
    }
}

/* Right before the M4 reset: the marks the new image writes, from zero. */
static void diag_before_reset() {
    shared_memory.m4_boot_stage = 0;
#ifdef PRALINE
    shared_memory.m4_streaming_marker = 0;
    shared_memory.m4_baseband_loops = 0;
    shared_memory.m4_dma_xfr_count = 0;
    shared_memory.m4_dma_wait_count = 0;
#endif
}
#endif

/* Right after the M4 reset that starts an image: no thread of the previous
 * image exists any more (halted, or reset mid-run), and the new image is
 * still in its start-up code, microseconds from any push of its own. Its
 * messages to the M0 must find the application queue empty and its write
 * lock free: a lock taken by a thread of an image that was stopped inside a
 * push would otherwise stay owned, and every later image's push fail, until
 * a reboot (MessageQueue::reinit). */
static void after_m4_reset() {
    load_stats.loads++;
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    start_diag.reset_t = chTimeNow();
#endif
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    if (!m4_reinit_queue) return;
#endif
    if (shared_memory.application_queue.reinit()) load_stats.stale_locks++;
}

void m4_restore_bundled() {
    if (bundled_reloader && !bundled_intact) {
        bundled_intact = bundled_reloader();
    }
}

bool m4_init(const spi_flash::image_tag_t image_tag, const memory::region_t to, const bool full_reset) {
    const spi_flash::chunk_t* chunk = reinterpret_cast<const spi_flash::chunk_t*>(spi_flash::images.base());
    while (chunk->tag) {
        if (chunk->tag == image_tag) {
            const void* src = &chunk->data[0];
            void* dst = reinterpret_cast<void*>(to.base());

            /* extract and initialize M4 code RAM */
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
            const systime_t t0 = chTimeNow();
            const uint8_t* const end = unlz4_end(src, dst, chunk->compressed_data_size);
            if (to.base() == memory::map::m4_code.base()) {
                /* unlz4_len always reads one match offset after the last (literal-only) sequence: the
                 * block's zero end mark, a 4-byte copy of itself; its end is 4 bytes past the image */
                uint32_t len = end - static_cast<const uint8_t*>(dst);
                if (len >= 4) len -= 4;
                diag_after_load(image_tag, len, t0);
                /* only for an image in m4_code: on the HackRF One the shared memory is the top of
                 * local SRAM 0, which the HackRF mode image (m4_code_hackrf) is loaded over */
                diag_before_reset();
            }
#else
            unlz4_len(src, dst, chunk->compressed_data_size);
#endif
            bundled_intact = false;

            /* M4 core is assumed to be sleeping with interrupts off, so we can mess
             * with its address space and RAM without concern.
             */
            LPC_CREG->M4MEMMAP = to.base();

            /* Reset M4 core and optionally all peripherals */
            LPC_RGU->RESET_CTRL[0] = (full_reset) ? (1 << 1)    // PERIPH_RST
                                                  : (1 << 13);  // M4_RST
            after_m4_reset();

            return true;
        }
        chunk = chunk->next();
    }
    return false;
}

void m4_init_prepared(const uint32_t m4_code, const bool full_reset) {
    /* M4 core is assumed to be sleeping with interrupts off, so we can mess
     * with its address space and RAM without concern.
     */
    LPC_CREG->M4MEMMAP = m4_code;
#if defined(EXTAPP_DEBUG) && EXTAPP_DEBUG
    start_diag.prev_tag = start_diag.tag;
    start_diag.tag = 0;
    start_diag.sum_state = 0;
    diag_before_reset();
#endif

    /* Reset M4 core and optionally all peripherals */
    LPC_RGU->RESET_CTRL[0] = (full_reset) ? (1 << 1)    // PERIPH_RST
                                          : (1 << 13);  // M4_RST
    after_m4_reset();

    return;
}

void m4_request_shutdown() {
    baseband::shutdown();
}

void m0_halt() {
    rgu::reset(rgu::Reset::M0APP);
    while (true) {
        port_wait_for_interrupt();
    }
}
