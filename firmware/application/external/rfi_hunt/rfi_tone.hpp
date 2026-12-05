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

/* Hunt audio of the RFI Hunt app: a tone whose pitch follows the level, a
 * Geiger click train, and short cues (gain stepped, trend). The app plays
 * them as AudioBeep requests; this unit only decides what and when. Levels in
 * centi-dB, times in ms. Integer only (host tested).
 *
 * Pitch law: f = f_lo 2^((L - ref) / S), S = dB per octave (default 9), so
 * equal dB steps are equal musical intervals. The window is three octaves
 * (300 Hz .. 2.4 kHz at the defaults); past the top the reference moves up two
 * octaves (the pitch falls back to 600 Hz) and the app plays the re-range cue,
 * as a ranging sniffer does; below the bottom for kDownMs it moves down two
 * octaves. A change smaller than the hysteresis keeps the pitch (no warble on
 * noise). */

#ifndef __RFI_TONE_HPP__
#define __RFI_TONE_HPP__

#include <cstddef>
#include <cstdint>

#include "rfi_math.hpp"

namespace ui::external_app::rfi_hunt {

class PitchLaw {
   public:
    static constexpr uint32_t kDownMs = 5000;
    struct Out {
        uint16_t hz;    /* 0: silent (below the squelch or no level) */
        int8_t rerange; /* +1 reference moved up, -1 down, 0 none */
    };

    void configure(uint16_t f_lo_hz, int32_t s_cdb, int32_t hyst_cdb) {
        f_lo_ = f_lo_hz < 50 ? 50 : f_lo_hz;
        s_ = s_cdb < 300 ? 300 : (s_cdb > 2000 ? 2000 : s_cdb);
        hyst_ = hyst_cdb < 0 ? 0 : hyst_cdb;
    }
    void reset() { started_ = false; }
    int32_t ref() const { return ref_; }
    /* Shift the reference (and the level last shown) by d, e.g. when the
     * level scale itself moved. */
    void shift(int32_t d) {
        ref_ += d;
        shown_ += d;
    }

    Out update(int32_t level_cdb, int32_t squelch_cdb, uint32_t now_ms) {
        Out o{0, 0};
        if (!started_) {
            started_ = true;
            ref_ = level_cdb - s_; /* start one octave up */
            shown_ = level_cdb;
            low_since_ = now_ms;
        }
        const int32_t d = level_cdb - shown_;
        if (d > hyst_ || d < -hyst_) shown_ = level_cdb;
        if (shown_ - ref_ > 3 * s_) {
            ref_ += 2 * s_;
            o.rerange = 1;
        }
        if (shown_ - ref_ < -s_ / 2) {
            if (now_ms - low_since_ >= kDownMs) {
                ref_ -= 2 * s_;
                o.rerange = -1;
                low_since_ = now_ms;
            }
        } else {
            low_since_ = now_ms;
        }
        if (level_cdb < squelch_cdb) return o;
        o.hz = pitch(shown_ - ref_);
        return o;
    }

    /* Pitch for a level x over the reference (may be negative). */
    uint16_t pitch(int32_t x) const {
        /* octaves in Q8 */
        int32_t q = static_cast<int32_t>((static_cast<int64_t>(x) * 256) / s_);
        if (q < -2 * 256) q = -2 * 256;
        if (q > 4 * 256) q = 4 * 256;
        /* f_lo x 2^(q/256): exp2_q8 needs q >= 0, so offset by 2 octaves */
        const uint32_t m = exp2_q8(q + 2 * 256 + 8 * 256); /* (4 .. 64) x 256 */
        const uint32_t hz = (f_lo_ * m) >> (8 + 2);
        return static_cast<uint16_t>(hz > 8000 ? 8000 : hz);
    }

   private:
    uint16_t f_lo_{300};
    int32_t s_{900};
    int32_t hyst_{75};
    int32_t ref_{0};
    int32_t shown_{0};
    uint32_t low_since_{0};
    bool started_{false};
};

/* Geiger clicks: none below the squelch; above it the rate grows by a decade
 * every kDecadeCdb (1 click a second at the squelch, 10 at +17.6 dB), capped
 * at kMaxRate (40, from +28 dB). A small pseudo random jitter makes it sound like a counter. */
class Clicker {
   public:
    static constexpr int32_t kDecadeCdb = 1760;
    static constexpr uint32_t kMaxRate = 40;
    static constexpr uint16_t kHz = 1800;
    static constexpr uint16_t kMs = 4;

    /* True when a click is due now. */
    bool due(int32_t level_cdb, int32_t squelch_cdb, uint32_t now_ms) {
        if (level_cdb < squelch_cdb) {
            started_ = false;
            return false;
        }
        const uint32_t interval = interval_ms(level_cdb - squelch_cdb);
        if (!started_) {
            started_ = true;
            last_ms_ = now_ms;
            next_ = interval;
            return true;
        }
        if (now_ms - last_ms_ < next_) return false;
        last_ms_ = now_ms;
        /* jitter +-25 % */
        seed_ = seed_ * 1103515245u + 12345u;
        const uint32_t j = (seed_ >> 16) % 51; /* 0..50 */
        next_ = interval * (75 + j) / 100;
        return true;
    }
    static uint32_t interval_ms(int32_t over_cdb) {
        if (over_cdb < 0) over_cdb = 0;
        if (over_cdb > 4000) over_cdb = 4000; /* past the cap; keeps exp2_q8 in range (q < 31 x 256) */
        /* rate = 10^(over / 1760) per second; 1000 / rate ms */
        const int32_t q = static_cast<int32_t>((static_cast<int64_t>(over_cdb) * 256 * 3322) / (kDecadeCdb * 1000)); /* log2(rate) Q8 */
        const uint32_t rate_q8 = exp2_q8(q + 8 * 256);
        uint32_t ms = rate_q8 ? (1000u * 256u) / rate_q8 : 1000u;
        const uint32_t min_ms = 1000 / kMaxRate;
        return ms < min_ms ? min_ms : (ms > 1000 ? 1000 : ms);
    }

   private:
    uint32_t last_ms_{0}, next_{1000}, seed_{12345};
    bool started_{false};
};

/* A cue: up to 4 notes (Hz, ms) with a gap after each. */
struct Cue {
    uint8_t n;
    uint16_t hz[4];
    uint8_t ms[4];
    uint8_t gap_ms;
};
constexpr Cue kCueGainDown{2, {1800, 1800, 0, 0}, {60, 60, 0, 0}, 50};      /* double beep: gain stepped down (range +1) */
constexpr Cue kCueGainUp{1, {450, 0, 0, 0}, {150, 0, 0, 0}, 0};             /* low beep: gain stepped up */
constexpr Cue kCueSaturated{3, {2200, 2200, 2200, 0}, {40, 40, 40, 0}, 30}; /* nothing left to step down */
constexpr Cue kCueRising{2, {700, 1100, 0, 0}, {50, 70, 0, 0}, 10};
constexpr Cue kCueFalling{2, {1100, 700, 0, 0}, {50, 70, 0, 0}, 10};
constexpr Cue kCueMark{1, {1000, 0, 0, 0}, {100, 0, 0, 0}, 0};
constexpr Cue kCueSaved{2, {900, 1400, 0, 0}, {60, 90, 0, 0}, 20};

/* Plays one cue at a time; while it plays the level tone is held. */
class CuePlayer {
   public:
    void play(const Cue& c, uint32_t now_ms) {
        cue_ = c;
        i_ = 0;
        next_ms_ = now_ms;
        active_ = c.n > 0;
    }
    bool active() const { return active_; }
    /* Call often (every display frame). True: start a note of hz for ms now. */
    bool poll(uint32_t now_ms, uint16_t& hz, uint16_t& ms) {
        if (!active_ || static_cast<int32_t>(now_ms - next_ms_) < 0) return false;
        if (i_ >= cue_.n) {
            active_ = false;
            return false;
        }
        hz = cue_.hz[i_];
        ms = cue_.ms[i_];
        next_ms_ = now_ms + cue_.ms[i_] + cue_.gap_ms;
        i_++;
        return true;
    }

   private:
    Cue cue_{0, {0, 0, 0, 0}, {0, 0, 0, 0}, 0};
    uint8_t i_{0};
    uint32_t next_ms_{0};
    bool active_{false};
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_TONE_HPP__*/
