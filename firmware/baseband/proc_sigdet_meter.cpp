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

#include "proc_sigdet_meter.hpp"
#include "sigdet_keep.hpp"
#include "portapack_shared_memory.hpp"
#include "event_m4.hpp"
#include "audio_dma.hpp"
#include "hal.h"

#include <cstring>

SigdetMeterProcessor::SigdetMeterProcessor() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    last_cycles_ = DWT->CYCCNT;
    drops_base_ = shared_memory.m4_buffer_missed;
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 2;
#endif
}

void SigdetMeterProcessor::execute(const buffer_c8_t& buffer) {
    const uint32_t start = DWT->CYCCNT;
    if (config_pending_) apply_config();

    if (mode_ == SignatureDetectConfigMessage::MODE_METER) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
        } else {
            if (morse_on_) {
                meter_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count, morse_);
                morse_.cic();
                /* one piece of a frame a buffer (a whole frame in one
                 * buffer ran over its 512 us: DMA buffers were lost) */
                sigdet::cw::Report mr;
                if (morse_.step() && morse_.take(mr)) send_morse(mr);
            } else {
                meter_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count);
            }
            if (fold_on_ && fold_.ready()) send_fold();
            sigdet::MeterReport r;
            if (hum_on_) {
                if (fold_on_ && meter_.take(r)) {
                    hum_.add_clip(r.clip);
                    send_meter(r);
                }
                sigdet::HumLevels lv;
                if (hum_.poll(ladder_, meter_, lv)) send_hum(lv);
            } else if (meter_.take(r)) {
                send_meter(r);
            }
        }
    } else if (mode_ == SignatureDetectConfigMessage::MODE_VERIFY) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
        } else {
            meter_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count, verifier_);
            verifier_.cic();
            vfy_cycles_ += DWT->CYCCNT - start;
            if (verifier_.done()) {
                send_verify(); /* the end decision runs here, once: ~1 ms */
                mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            }
        }
    } else if (mode_ == SignatureDetectConfigMessage::MODE_PULSE) {
        if (settle_left_) {
            settle_left_--;
            hop_skips_++;
        } else {
            pulse_.feed(reinterpret_cast<const int8_t*>(buffer.p), buffer.count);
            pulse_cycles_ += DWT->CYCCNT - start;
            if (pulse_.result().samples >= pulse_samples_) {
                send_pulse();
                mode_ = SignatureDetectConfigMessage::MODE_IDLE;
            }
        }
    }

    const uint32_t cycles = DWT->CYCCNT - start;
    busy_ += cycles;
    if (cycles > max_exec_cycles_) max_exec_cycles_ = cycles;
    keep_time();
}

/* A fresh boxcar and pulse detector (a retune or a bandwidth change); with
 * FLAG_HUM a fresh ladder, with FLAG_FOLD a fresh fold (its phase from this
 * block on), too. */
void SigdetMeterProcessor::apply_config() {
    config_pending_ = false;
    meter_.set_hum(nullptr);
    meter_.set_fold(nullptr);
    hum_on_ = false;
    fold_on_ = false;
    morse_on_ = false;
    if (req_mode_ == SignatureDetectConfigMessage::MODE_VERIFY) {
        meter_.configure(2); /* any boxcar: only the 4-sums are used */
        verifier_.begin(req_bw_hz_, req_ms_ ? req_ms_ : sigdet::vfy::kDefaultMs, {morse_.hann(), morse_.twr(), morse_.twi()});
        vfy_tag_ = req_channel_;
        vfy_cycles_ = 0;
        settle_left_ = settle_buffers;
        mode_ = SignatureDetectConfigMessage::MODE_VERIFY;
        return;
    }
    if (req_mode_ == SignatureDetectConfigMessage::MODE_PULSE) {
        pulse_.begin();
        pulse_samples_ = static_cast<uint32_t>(req_ms_ ? req_ms_ : 500) * (sigdet::pulse::kSampleRate / 1000);
        pulse_cycles_ = 0;
        vfy_tag_ = req_channel_;
        settle_left_ = settle_buffers;
        mode_ = SignatureDetectConfigMessage::MODE_PULSE;
        return;
    }
    if (req_mode_ != SignatureDetectConfigMessage::MODE_METER) {
        mode_ = SignatureDetectConfigMessage::MODE_IDLE;
        return;
    }
    meter_.configure(req_channel_);
    if (req_flags_ & SignatureDetectConfigMessage::FLAG_HUM) {
        hum_.begin(ladder_, meter_);
        hum_on_ = true;
    } else if (req_flags_ & SignatureDetectConfigMessage::FLAG_MORSE) {
        morse_.reset();
        morse_on_ = true;
    }
    if ((req_flags_ & SignatureDetectConfigMessage::FLAG_FOLD) && req_fold_ns_) {
        fold_ns_ = req_fold_ns_;
        fold_.configure(fold_ns_, sigdet::kHumWindowBlocks);
        meter_.set_fold(&fold_);
        fold_message.window = 0;
        fold_on_ = true;
    }
    settle_left_ = settle_buffers;
    mode_ = SignatureDetectConfigMessage::MODE_METER;
}

void SigdetMeterProcessor::send_meter(const sigdet::MeterReport& r) {
    meter_message.t_ms = t_ms_;
    meter_message.peak_cdb = sigdet::PowerMeter::to_cdb(r.peak);
    meter_message.mean_cdb = sigdet::PowerMeter::to_cdb(r.mean);
    meter_message.floor_cdb = sigdet::PowerMeter::to_cdb(r.floor);
    meter_message.pulses = r.pulses;
    meter_message.clip = r.clip;
    meter_message.period_us = r.period_us;
    meter_message.last_period_us = r.last_period_us;
    meter_message.width_us = r.width_us;
    meter_message.log2d = meter_.log2d();
    push(meter_message);
}

/* One ladder window to the M0 (by value, from the stack). */
void SigdetMeterProcessor::send_hum(const sigdet::HumLevels& levels) {
    SignatureDetectHumMessage m{};
    m.t_ms = t_ms_;
    m.levels = levels;
    m.clip = hum_.clip();
    m.level_cdb = sigdet::PowerMeter::to_cdb(hum_.mean());
    m.window = hum_.window();
    m.log2d = meter_.log2d();
    hum_windows_++;
    push(m);
}

/* One fold window to the M0, then the next window starts (the phase runs on). */
void SigdetMeterProcessor::send_fold() {
    auto& m = fold_message;
    m.t_ms = t_ms_;
    m.period_ns = fold_ns_; /* not req_fold_ns_: the event thread may have written the next config's already */
    for (size_t i = 0; i < rfi::kFoldBins; i++) m.bins_cdb[i] = sigdet::PowerMeter::to_cdb(fold_.mean(i));
    m.blocks = static_cast<uint16_t>(fold_.blocks());
    if (m.window < 0xFF) m.window++;
    m.log2d = meter_.log2d();
    fold_.restart();
    push(m);
}

/* One Morse test report to the M0 (from the processor's own message: the
 * report is ~80 bytes). */
void SigdetMeterProcessor::send_morse(const sigdet::cw::Report& r) {
    static_assert(SignatureDetectMorseMessage::kChars == sigdet::cw::kMaxChars, "chars");
    static_assert(SignatureDetectMorseMessage::kSpec == sigdet::cw::kSpec, "spec");
    auto& m = morse_message;
    m.t_ms = t_ms_;
    m.verdict = r.verdict;
    m.why = r.why;
    m.flags = r.flags;
    m.nchars = r.nchars;
    m.wpm10 = r.wpm10;
    m.marks = r.marks;
    m.snr_cdb = r.snr_cdb;
    m.nf_cdb = r.nf_cdb;
    m.off_hz = r.off_hz;
    m.key_bits = r.key_bits;
    std::memcpy(m.spec, r.spec, sizeof(m.spec));
    std::memcpy(m.chars, r.chars, sizeof(m.chars));
    std::memcpy(m.cflags, r.cflags, sizeof(m.cflags));
    push(m);
}

/* The park's verdict and features to the M0. */
void SigdetMeterProcessor::send_verify() {
    const uint32_t start = DWT->CYCCNT;
    SignatureDetectVerifyMessage m{};
    verifier_.finish(m.report);
    vfy_cycles_ += DWT->CYCCNT - start;
    m.t_ms = t_ms_;
    m.tag = vfy_tag_;
    m.cycles = vfy_cycles_;
    push(m);
}

/* The pulse park's counts (sigdet_pulse_park.hpp: nothing of a frame is in them). */
void SigdetMeterProcessor::send_pulse() {
    const uint32_t start = DWT->CYCCNT;
    SignatureDetectPulseMessage m{};
    m.res = pulse_.finish();
    pulse_cycles_ += DWT->CYCCNT - start;
    m.t_ms = t_ms_;
    m.tag = vfy_tag_;
    m.cycles = pulse_cycles_;
    push(m);
}

void SigdetMeterProcessor::keep_time() {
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
bool SigdetMeterProcessor::push(const T& message) {
    auto& q = shared_memory.application_queue;
    const size_t queued = q.len();
    if (queued > q_peak_) q_peak_ = static_cast<uint16_t>(queued);
    if (q.push(message)) return true;
    q_fail_++;
    return false;
}

void SigdetMeterProcessor::send_stats(uint32_t elapsed) {
    auto& m = stats_message;
    const uint16_t drops = shared_memory.m4_buffer_missed - drops_base_;
    m.drops = drops;
    m.drops_switch = drops; /* PSDT counts meter buffers as PHASE_IDLE, i.e. here */
    m.cpu_pct = static_cast<uint16_t>((static_cast<uint64_t>(busy_) * 100) / elapsed);
    busy_ = 0;
    m.chan = meter_.log2d();
    m.mode = mode_;
    m.max_exec_us = static_cast<uint16_t>(max_exec_cycles_ / cycles_per_us);
    max_exec_cycles_ = 0;
    m.hop_skips = hop_skips_;
    m.q_fail = q_fail_;
    m.qf_stats = qf_stats_;
    m.q_peak = q_peak_;
    q_peak_ = 0;
    m.hum_windows = hum_windows_;
    m.scratch = sigdet_keep::block();
    m.scratch_size = sigdet_keep::kSize;
    if (!push(m)) qf_stats_++;
}

void SigdetMeterProcessor::on_message(const Message* const message) {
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
            req_fold_ns_ = m.fold_period_ns;
            req_bw_hz_ = m.vfy_bw_hz;
            req_ms_ = m.vfy_ms;
            __asm__ volatile("" ::: "memory"); /* every req_ field written before the flag */
            config_pending_ = true;
            break;
        }

        case Message::ID::RxFs4Config:
            /* Below fs/4 the receiver tunes above the target (the target at
             * -fs/4): shift the other way. The bool is read once per buffer. */
            meter_.set_shift_up(reinterpret_cast<const RxFs4ConfigMessage*>(message)->direction == RxFs4Direction::Up);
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
#if defined(SIGDET_BOOT_STAGE)
    shared_memory.m4_boot_stage = 1; /* test builds: start-up code and static constructors done */
#endif
    audio::dma::init_audio_out(); /* for the beeps */
    EventDispatcher event_dispatcher{std::make_unique<SigdetMeterProcessor>()};
    event_dispatcher.run();
    return 0;
}
