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

#ifndef __PROC_SIGDET_METER_H__
#define __PROC_SIGDET_METER_H__

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"

#include "sigdet_meter.hpp"
#include "sigdet_morse.hpp"
#include "sigdet_verify.hpp"
#include "sigdet_pulse_park.hpp"

#include "message.hpp"

#include <cstdint>
#include <cstddef>

/* Fox hunt baseband of Signature Detect and RFI Hunt (PSDM, HackRF Pro): one
 * frequency. Signature Detect loads it when a fox hunt view on a frequency
 * opens, PSDT (detection) again when it closes; RFI Hunt runs on it except
 * for sweeps (PSDT's sweep mode). The same messages as PSDT's meter:
 * - SignatureDetectConfig MODE_METER: 4 Msps, the target at +fs/4 (tuned by
 *   the M0), channel = log2 of the boxcar (sigdet_meter.hpp);
 *   SignatureDetectMeterMessage every ~50 ms. With FLAG_HUM the block powers
 *   also go into the mains ladder (sigdet_hum.hpp, its own memory here), one
 *   SignatureDetectHumMessage per ~1 s window, and no meter reports, as in
 *   PSDT's hum dwell. With FLAG_FOLD (RFI Hunt's Characterise) the block
 *   powers also go into a mains-synchronous fold over fold_period_ns
 *   (rfi_fold.hpp), one SignatureDetectFoldMessage per ~1 s window, and the
 *   meter reports go on (with FLAG_HUM too). With FLAG_MORSE (Sig Detect's
 *   Fox Hunt below 30 MHz; not with FLAG_HUM) the meter's 4-sums also go
 *   into the Morse test (sigdet_morse.hpp: 31.25 kHz, 256 point FFT frames
 *   every 4 ms at the target +-4.9 kHz), one SignatureDetectMorseMessage
 *   every 262 ms (verdict, speed, tuning, the characters decoded since the
 *   last); the meter reports go on.
 * - MODE_VERIFY (a verification park, sigdet_verify.hpp): 4 Msps, the
 *   target at +fs/4 as for the meter; the meter's 4-sums go into the
 *   verifier (vfy_bw_hz wide, vfy_ms long), its window and FFT tables are
 *   MorseRx's. One SignatureDetectVerifyMessage at the end, then idle; no
 *   meter reports.
 * - Any other mode: idle.
 * - SignatureDetectStatsMessage every 500 ms: load, drops, mode, the queue
 *   counters, the hum counters, and the RAM lent to the app
 *   (sigdet_keep.hpp: the same block as PSDT's, which this image never
 *   touches). Counters start at 0 with the image.
 * - AudioBeep / BeepStopRequest: the views' beeps. */
class SigdetMeterProcessor : public BasebandProcessor {
   public:
    SigdetMeterProcessor();
    SigdetMeterProcessor(const SigdetMeterProcessor&) = delete;
    SigdetMeterProcessor& operator=(const SigdetMeterProcessor&) = delete;

    void execute(const buffer_c8_t& buffer) override;
    void on_message(const Message* const message) override;

   private:
    static constexpr uint32_t fs = 4000000;
    static constexpr uint32_t stats_period_cycles = 100000000; /* 500 ms at 200 MHz */
    static constexpr uint32_t cycles_per_ms = 200000;
    static constexpr uint32_t cycles_per_us = 200;
    /* Buffers not fed after a configuration: the M0 retunes just before it
     * sends it, so this one holds the synthesisers' settling (512 us). */
    static constexpr uint8_t settle_buffers = 1;

    /* Written by the event thread, applied by the baseband thread at the
     * start of its next buffer. */
    volatile bool config_pending_{false};
    uint8_t req_mode_{SignatureDetectConfigMessage::MODE_IDLE};
    uint8_t req_channel_{4};
    uint8_t req_flags_{0};
    uint32_t req_bw_hz_{0};
    uint16_t req_ms_{0};

    uint8_t mode_{SignatureDetectConfigMessage::MODE_IDLE};
    bool hum_on_{false};
    bool fold_on_{false};
    uint32_t req_fold_ns_{0};
    uint32_t fold_ns_{0}; /* the period the fold runs with (applied, baseband thread) */
    bool morse_on_{false};
    uint8_t settle_left_{0};

    sigdet::PowerMeter meter_{};
    sigdet::HumLadder ladder_{};
    sigdet::HumWindows hum_{};
    rfi::FoldAccumulator fold_{};
    sigdet::cw::MorseRx morse_{};
    sigdet::vfy::Verifier verifier_{};
    uint8_t vfy_tag_{0};
    /* MODE_PULSE: the pulse park (13 KB, on the image heap with the rest) */
    sigdet::pulse::Analyser pulse_{};
    uint32_t pulse_samples_{0}; /* the park's length */
    uint32_t pulse_cycles_{0};
    uint32_t vfy_cycles_{0};

    /* Counters, baseband thread. */
    uint16_t drops_base_{0};
    uint16_t hop_skips_{0};
    uint16_t q_fail_{0};
    uint16_t qf_stats_{0};
    uint16_t q_peak_{0};
    uint16_t hum_windows_{0};
    uint32_t max_exec_cycles_{0};

    /* Time keeping from the DWT cycle counter. */
    uint32_t last_cycles_{0};
    uint32_t ms_frac_cycles_{0};
    uint32_t t_ms_{0};
    uint32_t stats_cycles_{0};
    uint32_t busy_{0};

    SignatureDetectMeterMessage meter_message{};
    SignatureDetectStatsMessage stats_message{};
    SignatureDetectFoldMessage fold_message{};
    SignatureDetectMorseMessage morse_message{};

    void apply_config();
    void keep_time();
    void send_stats(uint32_t elapsed);
    void send_meter(const sigdet::MeterReport& r);
    void send_hum(const sigdet::HumLevels& levels);
    void send_fold();
    void send_morse(const sigdet::cw::Report& r);
    void send_verify();
    void send_pulse();
    template <typename T>
    bool push(const T& message);

    /* NB: Threads should be the last members in the class definition. */
    BasebandThread baseband_thread{fs, this, baseband::Direction::Receive};
};

#endif /*__PROC_SIGDET_METER_H__*/
