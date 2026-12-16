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

#include "proc_sigdet_ofdm.hpp"
#include "sigdet_keep.hpp"
#include "portapack_shared_memory.hpp"
#include "event_m4.hpp"
#include "audio_dma.hpp"
#include "hal.h"

/* The image heap is ~97 KB (the map: __heap_end__ - __heap_base__); the processor and BasebandThread's 16 KB
 * DMA buffer come from it, with room to spare. */
static_assert(sizeof(SigdetOfdmProcessor) <= 76 * 1024, "PSDO: the processor outgrew the image heap's budget");

SigdetOfdmProcessor::SigdetOfdmProcessor() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_cycles_ = DWT->CYCCNT;
    drops_base_ = shared_memory.m4_buffer_missed;
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 2;
#endif
}

void SigdetOfdmProcessor::execute(const buffer_c8_t& buffer) {
    const uint32_t start = DWT->CYCCNT;
    if (config_pending_) apply_config();

    if (mode_ == SignatureDetectConfigMessage::MODE_LTE) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
            lte_missed0_ = shared_memory.m4_buffer_missed;
        } else if (!lte_analysing_) {
            if (lte_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count)) {
                /* the park is complete: a buffer lost during it breaks the 5 ms and the sums */
                lte_.result().drops = static_cast<uint16_t>(shared_memory.m4_buffer_missed - lte_missed0_);
                lte_analysing_ = true;
            }
        } else if (lte_.step()) {
            lte_cycles_ += DWT->CYCCNT - start;
            send_lte();
            lte_analysing_ = false;
            mode_ = SignatureDetectConfigMessage::MODE_IDLE;
        }
        if (mode_ == SignatureDetectConfigMessage::MODE_LTE && lte_analysing_) lte_cycles_ += DWT->CYCCNT - start;
    } else if (mode_ == SignatureDetectConfigMessage::MODE_WOFDM) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
            wofdm_missed0_ = shared_memory.m4_buffer_missed;
            wofdm_missed_last_ = wofdm_missed0_;
            wofdm_prev_ = nullptr;
        } else {
            /* A lost buffer since the last call: a snapshot under way is not contiguous any more. */
            if (shared_memory.m4_buffer_missed != wofdm_missed_last_) {
                wofdm_missed_last_ = shared_memory.m4_buffer_missed;
                wofdm_.lost();
                wofdm_prev_ = nullptr;
            }
            /* A waiting preamble first (~0.1-0.2 M cycles: the buffers it overruns are lost, counted; the verdict does not
             * need every burst). This buffer may have been rewritten by the DMA meanwhile: it is not used. */
            if (wofdm_.pending()) {
                const uint32_t b0 = DWT->CYCCNT;
                wofdm_.step();
                wofdm_cycles_ += DWT->CYCCNT - b0;
                wofdm_prev_ = nullptr;
                busy_ += DWT->CYCCNT - start;
                keep_time();
                return;
            }
            const int8_t* p = reinterpret_cast<const int8_t*>(buffer.p);
            const bool done = wofdm_.feed(p, buffer.count, wofdm_prev_, buffer.count);
            wofdm_prev_ = p;
            if (done) {
                if (wofdm_.pending()) wofdm_.step();
                wofdm_.result().drops = static_cast<uint16_t>(shared_memory.m4_buffer_missed - wofdm_missed0_);
                send_wofdm();
                mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            }
        }
    }

    const uint32_t cycles = DWT->CYCCNT - start;
    busy_ += cycles;
    if (cycles > max_exec_cycles_) max_exec_cycles_ = cycles;
    keep_time();
}

void SigdetOfdmProcessor::apply_config() {
    config_pending_ = false;
    lte_analysing_ = false;
    if (req_mode_ == SignatureDetectConfigMessage::MODE_LTE) {
        const uint32_t ms = req_ms_ ? req_ms_ : 100;
        const uint8_t nr = ((req_flags_ & SignatureDetectConfigMessage::FLAG_NR15) ? sigdet::lte::Analyser::kNr15 : 0) |
                           ((req_flags_ & SignatureDetectConfigMessage::FLAG_NR30) ? sigdet::lte::Analyser::kNr30 : 0);
        lte_.begin(ms * (sigdet::lte::kSampleRate / 1000), nr);
        lte_cycles_ = 0;
        tag_ = req_channel_;
        settle_left_ = settle_buffers;
        lte_missed0_ = shared_memory.m4_buffer_missed;
        mode_ = SignatureDetectConfigMessage::MODE_LTE;
        return;
    }
    if (req_mode_ == SignatureDetectConfigMessage::MODE_WOFDM) {
        const uint32_t ms = req_ms_ ? req_ms_ : 200;
        wofdm_.begin(ms * (sigdet::wofdm::kSampleRate / 1000));
        wofdm_cycles_ = 0;
        wofdm_prev_ = nullptr;
        tag_ = req_channel_;
        settle_left_ = settle_buffers;
        wofdm_missed0_ = shared_memory.m4_buffer_missed;
        mode_ = SignatureDetectConfigMessage::MODE_WOFDM;
        return;
    }
    mode_ = SignatureDetectConfigMessage::MODE_IDLE;
}

/* The Wi-Fi park's counts (sigdet_wofdm_park.hpp: the L-SIG's rate and length as counts, nothing else). */
void SigdetOfdmProcessor::send_wofdm() {
    SignatureDetectWofdmMessage m{};
    m.res = wofdm_.result();
    m.res.cycles = wofdm_cycles_;
    m.t_ms = t_ms_;
    m.tag = tag_;
    push(m);
}

/* The park's measurements and verdict (sigdet_lte_park.hpp: no cell identity in them). */
void SigdetOfdmProcessor::send_lte() {
    SignatureDetectLteMessage m{};
    m.res = lte_.result();
    m.res.cycles = lte_cycles_;
    m.cap = lte_.capture(); /* the M0's test builds may copy it to the card before the next park */
    m.cap_bytes = static_cast<uint32_t>(lte_.capture_bytes());
    m.t_ms = t_ms_;
    m.tag = tag_;
    push(m);
}

void SigdetOfdmProcessor::keep_time() {
    const uint32_t now = DWT->CYCCNT;
    const uint32_t delta = now - last_cycles_;
    last_cycles_ = now;

    ms_frac_cycles_ += delta;
    if (ms_frac_cycles_ >= cycles_per_ms) {
        t_ms_ += ms_frac_cycles_ / cycles_per_ms;
        ms_frac_cycles_ %= cycles_per_ms;
    }

    stats_cycles_ += delta;
    if (stats_cycles_ >= stats_period_cycles) {
        send_stats(stats_cycles_);
        stats_cycles_ = 0;
    }
}

/* Never waits: a full queue (the M0 busy) costs the message, counted. */
template <typename T>
bool SigdetOfdmProcessor::push(const T& message) {
    auto& q = shared_memory.application_queue;
    const size_t queued = q.len();
    if (queued > q_peak_) q_peak_ = static_cast<uint16_t>(queued);
    if (q.push(message)) return true;
    q_fail_++;
    return false;
}

void SigdetOfdmProcessor::send_stats(uint32_t elapsed) {
    auto& m = stats_message;
    const uint16_t drops = shared_memory.m4_buffer_missed - drops_base_;
    m.drops = drops;
    m.drops_switch = drops;
    m.cpu_pct = static_cast<uint16_t>((static_cast<uint64_t>(busy_) * 100) / elapsed);
    busy_ = 0;
    m.chan = 0;
    m.mode = mode_;
    m.max_exec_us = static_cast<uint16_t>(max_exec_cycles_ / cycles_per_us);
    max_exec_cycles_ = 0;
    m.hop_skips = hop_skips_;
    m.q_fail = q_fail_;
    m.qf_stats = qf_stats_;
    m.q_peak = q_peak_;
    q_peak_ = 0;
    m.scratch = sigdet_keep::block();
    m.scratch_size = sigdet_keep::kSize;
    if (!push(m)) qf_stats_++;
}

void SigdetOfdmProcessor::on_message(const Message* const message) {
    switch (message->id) {
        case Message::ID::SignatureDetectConfig: {
            const auto& m = *reinterpret_cast<const SignatureDetectConfigMessage*>(message);
            /* The baseband thread preempts this one: no pending request while
             * the req_ fields are half written. */
            config_pending_ = false;
            __asm__ volatile("" ::: "memory");
            baseband_thread.set_sampling_rate(m.sampling_rate ? m.sampling_rate : fs);
            req_mode_ = m.mode;
            req_channel_ = m.channel;
            req_flags_ = m.flags;
            req_ms_ = m.vfy_ms;
            __asm__ volatile("" ::: "memory"); /* every req_ field written before the flag */
            config_pending_ = true;
            break;
        }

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
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 1; /* test builds: start-up code and static constructors done */
#endif
    audio::dma::init_audio_out(); /* for the beeps */
    EventDispatcher event_dispatcher{std::make_unique<SigdetOfdmProcessor>()};
    event_dispatcher.run();
    return 0;
}
