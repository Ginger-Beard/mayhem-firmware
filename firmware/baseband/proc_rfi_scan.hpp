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

#ifndef __PROC_RFI_SCAN_H__
#define __PROC_RFI_SCAN_H__

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"

#include "spec_an_engine.hpp"

#include "message.hpp"

#include <cstdint>
#include <cstddef>

/* RFI Hunt's sweep baseband (PRFI, HackRF Pro): the swept spectrum for the
 * Survey screen and Characterise's comb and Verify sweeps. The app loads it
 * for a sweep and the fox hunt image (PSDM: meter, hum ladder, fold) for
 * everything else.
 * - SpecAnConfig: served by spec_an::Engine exactly as in
 *   proc_wideband_spectrum (PSPE), so the M0 drives it with spec_an::Sweep.
 * - SignatureDetectStatsMessage every 500 ms: load, drops, mode (MODE_SWEEP
 *   while the engine runs) and the RAM lent to the app (sigdet_keep.hpp: the
 *   same block as PSDM's, which survives the switch between the two; this
 *   image touches it only through the sweep the app placed there).
 * - AudioBeep / BeepStopRequest: the app's tones and cues. */
class RfiScanProcessor : public BasebandProcessor {
   public:
    RfiScanProcessor();
    RfiScanProcessor(const RfiScanProcessor&) = delete;
    RfiScanProcessor& operator=(const RfiScanProcessor&) = delete;

    void execute(const buffer_c8_t& buffer) override;
    void on_message(const Message* const message) override;

   private:
    static constexpr uint32_t fs = 4000000;
    static constexpr uint32_t stats_period_cycles = 100000000; /* 500 ms at 200 MHz */
    static constexpr uint32_t cycles_per_us = 200;

    uint16_t drops_base_{0};
    uint16_t q_fail_{0};
    uint32_t max_exec_cycles_{0};
    uint32_t last_cycles_{0};
    uint32_t stats_cycles_{0};
    uint32_t busy_bb_{0};
    volatile uint32_t bb_total_{0}; /* the baseband thread's running total (wraps): the event thread subtracts its preemptions */
    volatile uint32_t busy_ev_{0};  /* cycles of sweep FFTs, event thread */
    uint32_t busy_ev_base_{0};

    spec_an::Engine sweep_engine{};
    SignatureDetectStatsMessage stats_message{};

    void send_stats(uint32_t elapsed);

    /* NB: Threads should be the last members in the class definition. */
    BasebandThread baseband_thread{fs, this, baseband::Direction::Receive};
};

#endif /*__PROC_RFI_SCAN_H__*/
