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

/* Level over time for the RFI Hunt screen: smoothing, peak hold, the history
 * graph (never cleared by a settings change: those are marked in it instead)
 * and the rising / level / falling trend. Levels in centi-dB, times in ms.
 * Integer only (host tested). */

#ifndef __RFI_TREND_HPP__
#define __RFI_TREND_HPP__

#include <cstddef>
#include <cstdint>

namespace ui::external_app::rfi_hunt {

constexpr int16_t kNoLevel = -32768;

/* Asymmetric smoothing in the dB domain: quick attack, slow release (the
 * report rate is ~20 a second: alpha 3/4 rising, 1/4 falling ~ 200 ms). */
class Smoother {
   public:
    void reset() { have_ = false; }
    int32_t add(int32_t x) {
        if (!have_) {
            y_ = x * 4;
            have_ = true;
        } else if (x * 4 > y_) {
            y_ += (x * 4 - y_) * 3 / 4;
        } else {
            y_ += (x * 4 - y_) / 4;
        }
        return value();
    }
    int32_t value() const { return have_ ? y_ / 4 : kNoLevel; }
    bool valid() const { return have_; }
    /* The scale moved by d (gain compensation changed). */
    void shift(int32_t d) { y_ += 4 * d; }

   private:
    int32_t y_{0};
    bool have_{false};
};

/* Peak hold that falls at decay cdB a second after kHoldMs, and the maximum
 * since the last reset. */
class PeakHold {
   public:
    static constexpr uint32_t kHoldMs = 1500;
    void reset() {
        hold_ = kNoLevel;
        max_ = kNoLevel;
    }
    void add(int32_t x, uint32_t now_ms, int32_t decay_cdb_s) {
        const int32_t h = hold(now_ms, decay_cdb_s);
        if (h == kNoLevel || x >= h) {
            hold_ = x;
            t_ = now_ms;
        }
        if (max_ == kNoLevel || x > max_) max_ = x;
    }
    int32_t hold(uint32_t now_ms, int32_t decay_cdb_s) const {
        if (hold_ == kNoLevel) return kNoLevel;
        const uint32_t age = now_ms - t_;
        if (age <= kHoldMs) return hold_;
        const uint32_t fall = (age - kHoldMs) * static_cast<uint32_t>(decay_cdb_s) / 1000;
        return fall > 20000 ? hold_ - 20000 : hold_ - static_cast<int32_t>(fall);
    }
    int32_t max() const { return max_; }
    void shift(int32_t d) {
        if (hold_ != kNoLevel) hold_ += d;
        if (max_ != kNoLevel) max_ += d;
    }

   private:
    int32_t hold_{kNoLevel}, max_{kNoLevel};
    uint32_t t_{0};
};

/* History columns: the strongest level of each column period, plus a mark
 * (a gain step, a retune, a user mark) shown as a tick. Columns advance with
 * time, not with reports, so a gap shows as a gap. */
template <size_t N>
class History {
   public:
    static constexpr size_t kN = N;
    enum Mark : uint8_t {
        MARK_NONE = 0,
        MARK_GAIN = 1,
        MARK_TUNE = 2,
        MARK_USER = 4,
    };
    explicit History(uint32_t column_ms)
        : col_ms_{column_ms} {
        for (auto& v : v_) v = kNoLevel;
    }
    void add(int32_t x, uint32_t now_ms) {
        tick(now_ms);
        if (cur_ == kNoLevel || x > cur_) cur_ = static_cast<int16_t>(x < -32000 ? -32000 : (x > 32000 ? 32000 : x));
    }
    void mark(uint8_t m) { cur_mark_ |= m; }
    void tick(uint32_t now_ms) {
        if (!started_) {
            started_ = true;
            t0_ = now_ms;
            return;
        }
        size_t steps = 0;
        while (now_ms - t0_ >= col_ms_ && steps < N + 1) {
            push();
            t0_ += col_ms_;
            steps++;
        }
        if (now_ms - t0_ >= col_ms_) t0_ = now_ms; /* long stall: resync */
    }
    /* Column i, 0 = oldest; kNoLevel = nothing in it. */
    int16_t at(size_t i) const { return v_[(head_ + i) % N]; }
    uint8_t mark_at(size_t i) const { return m_[(head_ + i) % N]; }
    /* The newest finished column. */
    int16_t last() const { return at(N - 1); }
    /* Shift every stored level by d (the compensation reference moved). */
    void shift(int32_t d) {
        for (auto& v : v_)
            if (v != kNoLevel) v = static_cast<int16_t>(v + d);
        if (cur_ != kNoLevel) cur_ = static_cast<int16_t>(cur_ + d);
    }

   private:
    int16_t v_[N];
    uint8_t m_[N]{};
    int16_t cur_{kNoLevel};
    uint8_t cur_mark_{0};
    size_t head_{0};
    uint32_t col_ms_;
    uint32_t t0_{0};
    bool started_{false};

    void push() {
        v_[head_] = cur_;
        m_[head_] = cur_mark_;
        head_ = (head_ + 1) % N;
        cur_ = kNoLevel;
        cur_mark_ = 0;
    }
};

/* Rising / level / falling from the least squares slope of the newest
 * columns of a history (spaced column_ms apart, gaps skipped), with
 * hysteresis between the states. */
class TimeTrend {
   public:
    enum State : int8_t {
        FALLING = -1,
        LEVEL = 0,
        RISING = 1,
    };
    static constexpr int32_t kOnCdbS = 100; /* 1 dB/s enters rising / falling */
    static constexpr int32_t kOffCdbS = 50; /* back under 0.5 dB/s: level */

    template <size_t N>
    State update(const History<N>& h, size_t columns, uint32_t column_ms) {
        if (columns > N) columns = N;
        int64_t n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (size_t k = 0; k < columns; k++) {
            const int16_t v = h.at(N - columns + k);
            if (v == kNoLevel) continue;
            const int64_t x = static_cast<int64_t>(k);
            n++;
            sx += x;
            sy += v;
            sxx += x * x;
            sxy += x * v;
        }
        valid_ = n >= static_cast<int64_t>(columns / 2) && n >= 3;
        if (!valid_) {
            state_ = LEVEL;
            slope_ = 0;
            return state_;
        }
        const int64_t den = n * sxx - sx * sx;
        /* cdB per column -> per second */
        slope_ = den ? static_cast<int32_t>((n * sxy - sx * sy) * 1000 / (den * static_cast<int64_t>(column_ms))) : 0;
        if (state_ == LEVEL) {
            if (slope_ >= kOnCdbS) state_ = RISING;
            if (slope_ <= -kOnCdbS) state_ = FALLING;
        } else if (state_ == RISING) {
            if (slope_ < kOffCdbS) state_ = slope_ <= -kOnCdbS ? FALLING : LEVEL;
        } else {
            if (slope_ > -kOffCdbS) state_ = slope_ >= kOnCdbS ? RISING : LEVEL;
        }
        return state_;
    }
    State state() const { return state_; }
    int32_t slope_cdb_s() const { return slope_; }
    bool valid() const { return valid_; }

   private:
    State state_{LEVEL};
    int32_t slope_{0};
    bool valid_{false};
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_TREND_HPP__*/
