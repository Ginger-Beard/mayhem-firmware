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

#include "proc_sigdet_measure.hpp"
#include "sigdet_keep.hpp"
#include "portapack_shared_memory.hpp"
#include "event_m4.hpp"
#include "hal.h"
#include "debug.hpp"

#include <cstring>

/* PSDX's heap holds this object and the baseband thread's DMA buffer, nothing else: 98,268 bytes
 * (__heap_base__..__heap_end__ in the v2 test build's map; .bss growth shrinks it) less 16,392 for the
 * buffer. With the 18,688-sample store ~15.2 KB stay free (measured: 35,080 free with 8,768 samples);
 * keep at least 12 KiB for the confirm stage's growth. */
static_assert(sizeof(SigdetMeasureProcessor) + 8 <= 98268 - 16392 - 12288, "PSDX heap budget");

SigdetMeasureProcessor::SigdetMeasureProcessor() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_cycles_ = DWT->CYCCNT;
    drops_base_ = shared_memory.m4_buffer_missed;
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 2;
#endif
}

void SigdetMeasureProcessor::execute(const buffer_c8_t& buffer) {
    const uint32_t start = DWT->CYCCNT;
    if (config_pending_) apply_config();

    if (mode_ == SignatureDetectConfigMessage::MODE_MEASURE) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
        } else {
            const uint16_t missed = shared_memory.m4_buffer_missed;
            if (!park_started_) { /* drops count from the park's first buffer */
                park_started_ = true;
                park_missed0_ = missed;
            }
            if (park_.capture_armed()) { /* this buffer is the store's first: losses from here on are inside it */
                store_started_ = true;
                store_missed0_ = missed;
            }
            park_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count, shift_up_);
            park_cycles_ += DWT->CYCCNT - start;
            if (park_.done()) {
                /* input buffers lost before the store began (locate, the switch: counted only) and while
                 * the store filled (the vector is flagged) */
                const uint16_t m0 = store_started_ ? store_missed0_ : missed;
                park_.note_drops(static_cast<uint16_t>(m0 - park_missed0_), static_cast<uint16_t>(missed - m0));
                send_measure(); /* every measurement runs here, once, from the stored samples */
                mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            }
        }
    } else if (mode_ == SignatureDetectConfigMessage::MODE_MEASURE_SYNC) {
        send_sync_pass(); /* from the store the last park left (no samples read) */
        mode_ = SignatureDetectConfigMessage::MODE_IDLE;
    }

    const uint32_t cycles = DWT->CYCCNT - start;
    busy_ += cycles;
    if (cycles > max_exec_cycles_) max_exec_cycles_ = cycles;
    keep_time();
}

void SigdetMeasureProcessor::apply_config() {
    config_pending_ = false;
    if (req_mode_ == SignatureDetectConfigMessage::MODE_MEASURE_SYNC) {
        mode_ = req_mode_;
        return;
    }
    if (req_mode_ != SignatureDetectConfigMessage::MODE_MEASURE) {
        mode_ = SignatureDetectConfigMessage::MODE_IDLE;
        return;
    }
    park_.begin(req_);
    park_cycles_ = 0;
    park_started_ = false;
    store_started_ = false;
    settle_left_ = settle_buffers;
    mode_ = SignatureDetectConfigMessage::MODE_MEASURE;
}

/* The park's feature vector to the M0. */
void SigdetMeasureProcessor::send_measure() {
    const uint32_t start = DWT->CYCCNT;
    auto& m = measure_message;
    park_.finish(m.fv);
    m.finish_cycles = DWT->CYCCNT - start;
    m.t_ms = t_ms_;
    m.cycles = park_cycles_;
    m.ms = static_cast<uint16_t>(park_.run_ms());
    m.r = static_cast<uint8_t>(park_.r());
    m.settle = settle_buffers;
    m.clip = park_.clip();
    m.drops = static_cast<uint16_t>(park_.drops() > 0xFFFFu ? 0xFFFFu : park_.drops());
    m.drops_pre = static_cast<uint16_t>(park_.drops_pre() > 0xFFFFu ? 0xFFFFu : park_.drops_pre());
    m.repark_r = static_cast<uint8_t>(park_.repark_r());
    m.stored = static_cast<uint16_t>(park_.stored());
    /* the image's real margins, after the deepest work it does (the measurement just above) */
    const uint32_t stk = get_free_stack_space();
    m.m4_stack_free = static_cast<uint16_t>(stk > 0xFFFFu ? 0xFFFFu : stk);
    m.m4_core_free = static_cast<uint32_t>(chCoreStatus());
    push(m);
}

/* The extra SYNC pass's answer: the park's message as sent, with the pass's results (sync.version 0: no store). */
void SigdetMeasureProcessor::send_sync_pass() {
    const uint32_t start = DWT->CYCCNT;
    auto& m = measure_message;
    park_.sync_pass(sreq_, m.sync);
    m.sync_pass = 1;
    m.finish_cycles = DWT->CYCCNT - start;
    m.t_ms = t_ms_;
    push(m);
    m.sync_pass = 0;
}

void SigdetMeasureProcessor::keep_time() {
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
bool SigdetMeasureProcessor::push(const T& message) {
    auto& q = shared_memory.application_queue;
    const size_t queued = q.len();
    if (queued > q_peak_) q_peak_ = static_cast<uint16_t>(queued);
    if (q.push(message)) return true;
    q_fail_++;
    return false;
}

/* n / d for n < 2^39 (a 32-bit count times 100) and d > 0: the quotient the 64-bit division gives, by binary long
 * division, so the image does not link libgcc's 64-bit divide (__aeabi_uldivmod / __udivmoddi4, ~750 bytes) for its
 * one use, the load figure below. */
static uint64_t div_u39(uint64_t n, uint32_t d) {
    uint64_t q = 0, r = 0;
    for (int i = 38; i >= 0; --i) {
        r = (r << 1) | ((n >> i) & 1u);
        if (r >= d) {
            r -= d;
            q |= 1ull << i;
        }
    }
    return q;
}

void SigdetMeasureProcessor::send_stats(uint32_t elapsed) {
    auto& m = stats_message;
    const uint16_t drops = shared_memory.m4_buffer_missed - drops_base_;
    m.drops = drops;
    m.drops_switch = drops;
    m.cpu_pct = static_cast<uint16_t>(div_u39(static_cast<uint64_t>(busy_) * 100u, elapsed));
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

void SigdetMeasureProcessor::on_message(const Message* const message) {
    switch (message->id) {
        case Message::ID::SignatureDetectConfig: {
            const auto& m = *reinterpret_cast<const SignatureDetectConfigMessage*>(message);
            /* The baseband thread preempts this one: no pending request while
             * the req_ fields are half written. */
            config_pending_ = false;
            __asm__ volatile("" ::: "memory");
            baseband_thread.set_sampling_rate(m.sampling_rate ? m.sampling_rate : fs);
            req_mode_ = m.mode;
            if (m.mode == SignatureDetectConfigMessage::MODE_MEASURE) {
                if (m.meas)
                    req_ = *m.meas; /* the M0 waits while this handler runs */
                else
                    req_mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            } else if (m.mode == SignatureDetectConfigMessage::MODE_MEASURE_SYNC) {
                if (m.meas_sync)
                    sreq_ = *m.meas_sync;
                else
                    req_mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            }
            __asm__ volatile("" ::: "memory"); /* every req_ field written before the flag */
            config_pending_ = true;
            break;
        }

        case Message::ID::RxFs4Config:
            /* Below fs/4 the receiver tunes above the target (the target at
             * -fs/4): shift the other way. */
            shift_up_ = reinterpret_cast<const RxFs4ConfigMessage*>(message)->direction == RxFs4Direction::Up;
            break;

        default:
            break;
    }
}

int main() {
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 1; /* test builds: start-up code and static constructors done */
#endif
    EventDispatcher event_dispatcher{std::make_unique<SigdetMeasureProcessor>()};
    event_dispatcher.run();
    return 0;
}
