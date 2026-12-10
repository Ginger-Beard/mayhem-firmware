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

#ifndef __PROC_SIGDET_MEASURE_H__
#define __PROC_SIGDET_MEASURE_H__

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"

#include "sigdet_measure.hpp"

#include "message.hpp"

#include <cstdint>
#include <cstddef>

/* Measure park baseband of Signature Detect (PSDX, HackRF Pro; built only
 * with EXTAPP_DEBUG for now, the preview of the design study's MEASURE
 * park). The app loads it as it loads PSDM for a verification park:
 * - SignatureDetectConfig MODE_MEASURE with meas (the request, copied here
 *   while the message is handled): 4 Msps, the target at +fs/4 (tuned by
 *   the M0); one settle buffer; the samples into the park (sigdet_measure.hpp
 *   Park: 4-sum and CIC by R from the request's width, locate slice, capture
 *   slice into a store; nothing heavier while samples come in); at its end
 *   every measurement from the store (once, ~0.3-1 s; the input is not
 *   read meanwhile) and one SignatureDetectMeasureMessage with the feature
 *   vector, flagged when buffers were lost while the store filled (losses
 *   before it, in locate and at the switch, are counted apart), or with a
 *   re-park request instead of a measurement (R = 2 with half-bands), then
 *   idle.
 * - MODE_MEASURE_SYNC with meas_sync (copied here): the extra SYNC pass over
 *   the last park's stored samples (Park::sync_pass: the templates sliced as
 *   the park's own, no new park, the input not read meanwhile), one
 *   SignatureDetectMeasureMessage with sync_pass = 1, then idle.
 * - Any other mode: idle.
 * - SignatureDetectStatsMessage every 500 ms, as PSDM (load, drops, mode,
 *   queue counters, the lent RAM, which this image never touches). */
class SigdetMeasureProcessor : public BasebandProcessor {
   public:
    SigdetMeasureProcessor();
    SigdetMeasureProcessor(const SigdetMeasureProcessor&) = delete;
    SigdetMeasureProcessor& operator=(const SigdetMeasureProcessor&) = delete;

    void execute(const buffer_c8_t& buffer) override;
    void on_message(const Message* const message) override;

   private:
    static constexpr uint32_t fs = 4000000;
    static constexpr uint32_t stats_period_cycles = 100000000; /* 500 ms at 200 MHz */
    static constexpr uint32_t cycles_per_ms = 200000;
    static constexpr uint32_t cycles_per_us = 200;
    static constexpr uint8_t settle_buffers = 1;

    /* Written by the event thread, applied by the baseband thread at the
     * start of its next buffer. */
    volatile bool config_pending_{false};
    uint8_t req_mode_{SignatureDetectConfigMessage::MODE_IDLE};
    sigdet::fv::MeasureRequest req_{};
    sigdet::fv::SyncRequest sreq_{};

    uint8_t mode_{SignatureDetectConfigMessage::MODE_IDLE};
    uint8_t settle_left_{0};
    bool shift_up_{false}; /* RxFs4Config: the target at -fs/4 */
    sigdet::ms::Park park_{};
    uint32_t park_cycles_{0};
    bool park_started_{false};
    bool store_started_{false};
    uint16_t park_missed0_{0};
    uint16_t store_missed0_{0};

    /* Counters, baseband thread. */
    uint16_t drops_base_{0};
    uint16_t hop_skips_{0};
    uint16_t q_fail_{0};
    uint16_t qf_stats_{0};
    uint16_t q_peak_{0};
    uint32_t max_exec_cycles_{0};

    /* Time keeping from the DWT cycle counter. */
    uint32_t last_cycles_{0};
    uint32_t ms_frac_cycles_{0};
    uint32_t t_ms_{0};
    uint32_t stats_cycles_{0};
    uint32_t busy_{0};

    SignatureDetectStatsMessage stats_message{};
    SignatureDetectMeasureMessage measure_message{};

    void apply_config();
    void keep_time();
    void send_stats(uint32_t elapsed);
    void send_measure();
    void send_sync_pass();
    template <typename T>
    bool push(const T& message);

    /* NB: Threads should be the last members in the class definition. */
    BasebandThread baseband_thread{fs, this, baseband::Direction::Receive};
};

#endif /*__PROC_SIGDET_MEASURE_H__*/
