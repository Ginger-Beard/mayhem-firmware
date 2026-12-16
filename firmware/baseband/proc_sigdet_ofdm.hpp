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

#ifndef __PROC_SIGDET_OFDM_H__
#define __PROC_SIGDET_OFDM_H__

#include "baseband_processor.hpp"
#include "baseband_thread.hpp"

#include "sigdet_lte.hpp"
#include "sigdet_wofdm.hpp"

#include "message.hpp"

#include <cstdint>
#include <cstddef>

/* OFDM park image of Signature Detect (PSDO, HackRF Pro): the parks whose
 * keys need more RAM than PSDM has, loaded for one park as PSDM is for a
 * verification park, PSDT again after it.
 * - SignatureDetectConfig MODE_LTE (sigdet_lte.hpp): 1.92 Msps with the
 *   candidate centre at 0 Hz (the M0 tunes target = centre + fs/4); vfy_ms
 *   of park (the key A sums), the first 10.33 ms stored for key B; then the
 *   analysis one step per DMA buffer; one SignatureDetectLteMessage, idle.
 *   FLAG_NR15: the analysis also searches the capture for an NR (15 kHz SCS)
 *   SS block after the LTE keys when key A holds (~2 s more); FLAG_NR30: the
 *   30 kHz SCS search at the park's centre (key A' from the stored capture).
 *   A park during which a DMA buffer was lost reports drops (no name).
 * - MODE_WOFDM (sigdet_wofdm.hpp): 20 Msps with the channel centre at 0 Hz
 *   for vfy_ms; a burst gate every sample, a burst's preamble analysed
 *   (STF, L-SIG) between DMA buffers; one SignatureDetectWofdmMessage
 *   (counts only), then idle.
 * - Any other mode: idle.
 * - SignatureDetectStatsMessage every 500 ms (load, drops, mode, the queue
 *   counters, and the RAM lent to the app: sigdet_keep.hpp, the same block
 *   as PSDT's and PSDM's, which this image never touches).
 * - AudioBeep / BeepStopRequest: the views' beeps (as PSDM). */
class SigdetOfdmProcessor : public BasebandProcessor {
   public:
    SigdetOfdmProcessor();
    SigdetOfdmProcessor(const SigdetOfdmProcessor&) = delete;
    SigdetOfdmProcessor& operator=(const SigdetOfdmProcessor&) = delete;

    void execute(const buffer_c8_t& buffer) override;
    void on_message(const Message* const message) override;

   private:
    static constexpr uint32_t fs = sigdet::lte::kSampleRate;
    static constexpr uint32_t stats_period_cycles = 100000000; /* 500 ms at 200 MHz */
    static constexpr uint32_t cycles_per_ms = 200000;
    static constexpr uint32_t cycles_per_us = 200;
    /* Buffers not used after a configuration: the M0 retunes and changes
     * the rate (the gateware's decimation) just before it sends it. */
    static constexpr uint8_t settle_buffers = 3;

    /* Written by the event thread, applied by the baseband thread at the
     * start of its next buffer. */
    volatile bool config_pending_{false};
    uint8_t req_mode_{SignatureDetectConfigMessage::MODE_IDLE};
    uint8_t req_channel_{0};
    uint8_t req_flags_{0};
    uint16_t req_ms_{0};

    uint8_t mode_{SignatureDetectConfigMessage::MODE_IDLE};
    uint8_t settle_left_{0};
    uint8_t tag_{0};

    /* MODE_LTE: the analyser (~62 KB, on the image heap with the processor) */
    sigdet::lte::Analyser lte_{};
    bool lte_analysing_{false};
    uint16_t lte_missed0_{0};
    uint32_t lte_cycles_{0};
    /* MODE_WOFDM: the Wi-Fi OFDM preamble analyser (~2 KB) */
    sigdet::wofdm::Analyser wofdm_{};
    const int8_t* wofdm_prev_{nullptr};
    uint16_t wofdm_missed0_{0};
    uint16_t wofdm_missed_last_{0};
    uint32_t wofdm_cycles_{0};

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

    void apply_config();
    void keep_time();
    void send_stats(uint32_t elapsed);
    void send_lte();
    void send_wofdm();
    template <typename T>
    bool push(const T& message);

    /* NB: Threads should be the last members in the class definition. */
    BasebandThread baseband_thread{fs, this, baseband::Direction::Receive};
};

#endif /*__PROC_SIGDET_OFDM_H__*/
