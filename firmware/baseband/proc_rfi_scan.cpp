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

#include "proc_rfi_scan.hpp"
#include "sigdet_keep.hpp"
#include "portapack_shared_memory.hpp"
#include "event_m4.hpp"
#include "audio_dma.hpp"
#include "hal.h"

RfiScanProcessor::RfiScanProcessor() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_cycles_ = DWT->CYCCNT;
    drops_base_ = shared_memory.m4_buffer_missed;
}

void RfiScanProcessor::execute(const buffer_c8_t& buffer) {
    const uint32_t start = DWT->CYCCNT;
    if (sweep_engine.active()) sweep_engine.execute(buffer);

    const uint32_t now = DWT->CYCCNT;
    const uint32_t cycles = now - start;
    busy_bb_ += cycles;
    bb_total_ = bb_total_ + cycles;
    if (cycles > max_exec_cycles_) max_exec_cycles_ = cycles;
    stats_cycles_ += now - last_cycles_;
    last_cycles_ = now;
    if (stats_cycles_ >= stats_period_cycles) {
        send_stats(stats_cycles_);
        stats_cycles_ = 0;
    }
}

void RfiScanProcessor::send_stats(uint32_t elapsed) {
    const uint32_t ev = busy_ev_;
    const uint32_t busy = busy_bb_ + (ev - busy_ev_base_);
    busy_ev_base_ = ev;
    busy_bb_ = 0;
    auto& m = stats_message;
    const uint16_t drops = shared_memory.m4_buffer_missed - drops_base_;
    m.drops = drops;
    m.drops_sweep = drops;
    m.cpu_pct = static_cast<uint16_t>((static_cast<uint64_t>(busy) * 100) / elapsed);
    m.mode = sweep_engine.active() ? SignatureDetectConfigMessage::MODE_SWEEP : SignatureDetectConfigMessage::MODE_IDLE;
    m.max_exec_us = static_cast<uint16_t>(max_exec_cycles_ / cycles_per_us);
    max_exec_cycles_ = 0;
    m.q_fail = q_fail_;
    m.scratch = sigdet_keep::block();
    m.scratch_size = sigdet_keep::kSize;
    if (!shared_memory.application_queue.push(m)) q_fail_++;
}

void RfiScanProcessor::on_message(const Message* const message) {
    switch (message->id) {
        case Message::ID::SpecAnConfig:
            sweep_engine.configure(*reinterpret_cast<const SpecAnConfigMessage*>(message), nullptr, baseband_thread);
            break;

        /* EVT_MASK_SPECTRUM: sweep FFTs due. The load counted is this
         * thread's own time, without the baseband thread's preemptions. */
        case Message::ID::UpdateSpectrum:
            if (sweep_engine.active()) {
                const uint32_t start = DWT->CYCCNT;
                const uint32_t bb0 = bb_total_;
                sweep_engine.process_pending();
                busy_ev_ = busy_ev_ + ((DWT->CYCCNT - start) - (bb_total_ - bb0));
            }
            break;

        case Message::ID::AudioBeep: {
            const auto& m = *reinterpret_cast<const AudioBeepMessage*>(message);
            audio::dma::beep_start(m.freq, m.sample_rate, m.duration_ms);
            break;
        }

        case Message::ID::RequestSignal:
            if (reinterpret_cast<const RequestSignalMessage*>(message)->signal == RequestSignalMessage::Signal::BeepStopRequest)
                audio::dma::beep_stop();
            break;

        default:
            break;
    }
}

int main() {
    audio::dma::init_audio_out(); /* for the tones and cues */
    EventDispatcher event_dispatcher{std::make_unique<RfiScanProcessor>()};
    event_dispatcher.run();
    return 0;
}
