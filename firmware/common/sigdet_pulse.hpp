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

/* Pulse timing gate of the track meter, app side (Signature Detect Track,
 * RFI Hunt Characterise): is there a trustworthy pulse reading in the
 * meter's reports, and what is it? Header only, integer only, no ChibiOS
 * (host tested: rf_test dd_pulse_test).
 *
 * The meter (baseband/sigdet_meter.hpp) reports every ~50 ms the pulse starts
 * of the interval, the median of its last <= 8 start-to-start gaps, the
 * latest gap and the latest pulse width, all to a 256 us block. On its own
 * that misleads (field logs of 2026-11/12): a single noise block over +6 dB
 * is a pulse; the ring never ages, so after the pulses stop the last median
 * is reported for ever (one value in 52 Track rows in a row); and the median
 * of random gaps reads like a period.
 *
 * The gate looks only at reports with a new pulse (pulses > 0; repeated
 * reports add nothing). Each such report is one sample: its latest gap.
 * - A sample agrees when the latest gap is within kTolDiv (20 %) of the
 *   median, at least one block (kTolMinUs: a period of a few blocks jitters
 *   by one), the median is kMinPeriodUs or more (below 4 blocks the period
 *   is quantisation), and the gap is also within that of the previous
 *   agreeing sample. The latest gap is one of the 8 the median is taken
 *   from, so it alone agrees with the median for ~1 in 4 random reports;
 *   with the samples (~50 ms apart) agreeing with each other as well, 4 in
 *   a row, and the 4-block floor, random one-block pulses (host model, mean
 *   gaps 0.5 ms .. 1 s) read valid in under 0.3 % of reports, where 3
 *   agreements with the median alone let 1-5 % through (80 % for the
 *   fastest); 14 kHz noise through the real meter: the raw median was there
 *   in 91 % of the reports, the gate none.
 * - kAgree (4) agreeing samples in a row make the reading valid: about
 *   200 ms for a mains-rate source, 2 + 4 pulses for a slow one. Within
 *   kIrrMemoryMs (2 s) of a disagreeing sample it takes kAgreeIrr (9): the
 *   device (build 15, Track at 220 kHz, no source) read "ok" in ~4 % of the
 *   rows, periods ~52 ms: a train on ~50 ms slots with about half of them
 *   empty (gaps of 1, 2, 3 .. slots) gives 4 single-slot gaps in a row that
 *   often (host model: 4.7 % at 45 % filled; with 9 after an irregularity
 *   0 % at 45 %, 0.4 % at 50 %, 2.2 % at 60 %). A steady source has no
 *   disagreeing sample and still takes 4; one after noise, a missed pulse or
 *   a retune's transient takes 9 (0.45 s at the mains rate).
 * - Valid, one disagreeing sample is let through (a missed or extra pulse
 *   of a real source); the second in a row ends it.
 * - Expiry: no new pulse within kExpirePeriods (3) median periods, at least
 *   kExpireMinMs (5 reports, so a fast source missing a report or two
 *   stays) and at most kExpireMaxMs (5 s: sources slower than that never
 *   become valid) - the reading and the run of samples are cleared.
 * - reset() on retune, bandwidth change or meter reconfigure; a change of
 *   the reports' boxcar (log2d) or the M4 clock running backwards resets
 *   too.
 * Accepted trade-off: an irregular real pulser (arcing) reads "no pulse";
 * so does one whose start-to-start gaps alternate (two pulses a cycle). */

#ifndef __SIGDET_PULSE_HPP__
#define __SIGDET_PULSE_HPP__

#include <cstdint>

namespace sigdet {

class PulseGate {
   public:
    enum State : uint8_t {
        NONE,      /* no new pulse within the expiry time (or none yet) */
        WAIT,      /* pulses arriving, regular so far, not yet kAgree samples */
        IRREGULAR, /* pulses arriving, the latest sample disagreed */
        VALID,     /* a trustworthy period */
    };
    static constexpr uint8_t kAgree = 4;
    static constexpr uint8_t kAgreeIrr = 9;         /* within kIrrMemoryMs of a disagreeing sample */
    static constexpr uint32_t kIrrMemoryMs = 2000;
    static constexpr uint32_t kTolDiv = 5; /* 20 % */
    static constexpr uint32_t kTolMinUs = 256;
    static constexpr uint32_t kMinPeriodUs = 1024;
    static constexpr uint8_t kMissHold = 1;
    static constexpr uint32_t kExpirePeriods = 3;
    static constexpr uint32_t kExpireMinMs = 250;
    static constexpr uint32_t kExpireMaxMs = 5000;

    void reset() { *this = PulseGate{}; }

    /* One meter report (SignatureDetectMeterMessage fields; t_ms the M4's). */
    void feed(uint32_t t_ms, uint16_t pulses, uint32_t period_us, uint32_t last_period_us, uint32_t width_us, uint8_t log2d) {
        if (started_ && (log2d != log2d_ || static_cast<int32_t>(t_ms - t_ms_) < 0)) reset();
        started_ = true;
        log2d_ = log2d;
        t_ms_ = t_ms;
        if (state_ != NONE && t_ms - pulse_ms_ > expire_ms()) clear();
        if (!pulses) return;
        pulse_ms_ = t_ms;
        if (!period_us) { /* fewer than two gaps since the meter started */
            if (state_ != VALID) state_ = WAIT;
            return;
        }
        const bool fits = period_us >= kMinPeriodUs && close(last_period_us, period_us);
        if (fits && (!streak_ || close(last_period_us, prev_us_))) {
            if (streak_ < 255) streak_++;
            miss_ = 0;
            prev_us_ = last_period_us;
            ref_us_ = period_us;
            const uint8_t need = (irr_seen_ && t_ms - irr_ms_ < kIrrMemoryMs) ? kAgreeIrr : kAgree;
            if (state_ == VALID || streak_ >= need) {
                state_ = VALID;
                period_us_ = period_us;
                width_us_ = width_us;
            } else {
                state_ = WAIT;
            }
            return;
        }
        /* Disagrees: a new run may start from this sample. */
        irr_seen_ = true;
        irr_ms_ = t_ms;
        streak_ = fits ? 1 : 0;
        if (fits) {
            prev_us_ = last_period_us;
            ref_us_ = period_us;
        }
        if (state_ == VALID && miss_ < kMissHold) {
            miss_++; /* the reading holds */
            return;
        }
        miss_ = 0;
        state_ = fits ? WAIT : IRREGULAR;
    }

    bool valid() const { return state_ == VALID; }
    State state() const { return state_; }
    uint32_t period_us() const { return state_ == VALID ? period_us_ : 0; }
    uint32_t width_us() const { return state_ == VALID ? width_us_ : 0; }

    static const char* state_name(State s) {
        return s == VALID ? "ok" : (s == WAIT ? "wait" : (s == IRREGULAR ? "irr" : "none"));
    }
    /* a within 20 % (at least one block) of ref */
    static bool close(uint32_t a, uint32_t ref) {
        const uint32_t d = a > ref ? a - ref : ref - a;
        const uint32_t tol = ref / kTolDiv;
        return d <= (tol > kTolMinUs ? tol : kTolMinUs);
    }
    /* No new pulse for longer than this clears the reading. */
    uint32_t expire_ms() const {
        if (!ref_us_) return kExpireMaxMs;
        const uint32_t ms = ref_us_ / 1000u * kExpirePeriods;
        return ms < kExpireMinMs ? kExpireMinMs : (ms > kExpireMaxMs ? kExpireMaxMs : ms);
    }

   private:
    uint32_t t_ms_{0};      /* the latest report */
    uint32_t pulse_ms_{0};  /* the latest report with a new pulse */
    uint32_t prev_us_{0};   /* the previous agreeing sample's gap */
    uint32_t ref_us_{0};    /* the median of the run (expiry) */
    uint32_t period_us_{0}; /* the reading */
    uint32_t width_us_{0};
    uint32_t irr_ms_{0};    /* the latest disagreeing sample (irr_seen_) */
    uint8_t streak_{0};     /* agreeing samples in a row */
    uint8_t miss_{0};
    uint8_t log2d_{0};
    State state_{NONE};
    bool started_{false};
    bool irr_seen_{false};

    void clear() {
        state_ = NONE;
        streak_ = miss_ = 0;
        prev_us_ = ref_us_ = period_us_ = width_us_ = 0;
    }
};

} /* namespace sigdet */

#endif /*__SIGDET_PULSE_HPP__*/
