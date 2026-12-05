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

/* Mains-synchronous fold: a software line-triggered scope. The channel power
 * of the track meter (one value per 256 us block, sigdet_meter.hpp) is folded
 * modulo the mains period into kFoldBins phase bins, so a source that bursts
 * at a fixed point of the mains cycle (arcing, dimmers, rectifiers) stands up
 * as peaks at fixed phases, and two sources show as two sets of peaks.
 * Header only, no ChibiOS (host tested).
 *
 * FoldAccumulator runs on the M4 (PSDT MODE_METER with FLAG_FOLD): float
 * sums, one window (~1 s, ~60 cycles) per result; the phase runs on across
 * windows (nominal period), so successive windows line up while the mains
 * holds its nominal frequency, and drift by 64 x (f - f_nominal) bins a
 * second otherwise. The M0 aligns each window to its running average by
 * circular cross-correlation (fold_best_lag) before adding it, which also
 * measures the mains frequency error. Folds travel as centi-dB per bin. */

#ifndef __RFI_FOLD_HPP__
#define __RFI_FOLD_HPP__

#include <cstddef>
#include <cstdint>

namespace rfi {

constexpr size_t kFoldBins = 64;
constexpr uint32_t kFoldBlockNs = 256000; /* the meter's block at 4 Msps */

class FoldAccumulator {
   public:
    /* period_ns: the mains period (16,666,667 for 60 Hz); window: blocks per
     * result. */
    __attribute__((noinline, cold)) void configure(uint32_t period_ns, uint32_t window) {
        step_ = period_ns ? static_cast<uint32_t>((static_cast<uint64_t>(kFoldBlockNs) << 32) / period_ns) : 0;
        window_ = window ? window : 1;
        phase_ = 0;
        restart();
    }
    void add(float p) {
        const uint32_t b = phase_ >> 26; /* top 6 bits: 64 bins */
        acc_[b] += p;
        cnt_[b]++;
        phase_ += step_;
        n_++;
    }
    bool ready() const { return n_ >= window_; }
    /* Mean power of bin i over the window (0 if the bin got nothing). */
    float mean(size_t i) const { return cnt_[i] ? acc_[i] / static_cast<float>(cnt_[i]) : 0.0f; }
    uint32_t blocks() const { return n_; }
    __attribute__((noinline)) void restart() {
        for (size_t i = 0; i < kFoldBins; i++) {
            acc_[i] = 0.0f;
            cnt_[i] = 0;
        }
        n_ = 0;
    }

   private:
    float acc_[kFoldBins]{};
    uint16_t cnt_[kFoldBins]{};
    uint32_t phase_{0}, step_{0}, window_{1}, n_{0};
};

/* ---- M0 side: folds as int16 centi-dB per bin ---- */

/* Mean of a fold (cdB). */
inline int32_t fold_mean(const int16_t* f) {
    int32_t s = 0;
    for (size_t i = 0; i < kFoldBins; i++) s += f[i];
    return s / static_cast<int32_t>(kFoldBins);
}

/* Circular cross-correlation of b against a (each mean removed): the lag
 * (b shifted left by lag bins best matches a) and the correlation
 * coefficient x 1000 at it (-1000..1000; 0 when either is flat). */
inline int32_t fold_best_lag(const int16_t* a, const int16_t* b, int32_t& lag, int32_t centre = 0, int32_t half = static_cast<int32_t>(kFoldBins / 2)) {
    const int32_t ma = fold_mean(a), mb = fold_mean(b);
    int64_t ea = 0, eb = 0;
    for (size_t i = 0; i < kFoldBins; i++) {
        const int32_t x = a[i] - ma, y = b[i] - mb;
        ea += static_cast<int64_t>(x) * x;
        eb += static_cast<int64_t>(y) * y;
    }
    lag = 0;
    if (ea <= 0 || eb <= 0) return 0;
    int64_t best = INT64_MIN;
    for (size_t l = 0; l < kFoldBins; l++) {
        /* only lags within half of centre (circular) */
        int32_t dl = (static_cast<int32_t>(l) - centre) % static_cast<int32_t>(kFoldBins);
        if (dl < -static_cast<int32_t>(kFoldBins / 2)) dl += static_cast<int32_t>(kFoldBins);
        if (dl >= static_cast<int32_t>(kFoldBins / 2)) dl -= static_cast<int32_t>(kFoldBins);
        if (dl < -half || dl > half) continue;
        int64_t s = 0;
        for (size_t i = 0; i < kFoldBins; i++) s += static_cast<int64_t>(a[i] - ma) * (b[(i + l) % kFoldBins] - mb);
        if (s > best) {
            best = s;
            lag = static_cast<int32_t>(l);
        }
    }
    /* best / sqrt(ea eb) x 1000, integer: compare squares */
    const bool neg = best < 0;
    const uint64_t num = static_cast<uint64_t>(neg ? -best : best);
    /* r^2 x 1e6 = num^2 x 1e6 / (ea eb), scaled down to stay in 64 bits */
    uint64_t n2 = num, d1 = static_cast<uint64_t>(ea), d2 = static_cast<uint64_t>(eb);
    while (n2 > 0xFFFFFFFFull || d1 > 0xFFFFFFFFull || d2 > 0xFFFFFFFFull) {
        n2 >>= 1;
        d1 >>= 1;
        d2 >>= 1;
    }
    if (!d1 || !d2) return 0;
    /* r = n2 / sqrt(d1 d2): r x 1000 = n2 x 1000 / sqrt(d1 d2) */
    uint64_t prod = d1 * d2, root = 0, bit = static_cast<uint64_t>(1) << 62;
    while (bit > prod) bit >>= 2;
    while (bit) {
        if (prod >= root + bit) {
            prod -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    if (!root) return 0;
    uint64_t r = n2 * 1000 / root;
    if (r > 1000) r = 1000;
    return neg ? -static_cast<int32_t>(r) : static_cast<int32_t>(r);
}

/* Running average of aligned windows: each new window is rotated by its best
 * lag against the average (once there is one) and added with weight 1/w
 * (w grows to `depth`, an exponential average after that). */
class FoldAverage {
   public:
    void reset() {
        n_ = 0;
        last_lag_ = 0;
        drift_ = 0;
    }
    /* Returns the alignment correlation x 1000 (1000 for the first window). */
    int32_t add(const int16_t* live, uint16_t depth) {
        int32_t lag = 0, r = 1000;
        if (n_) {
            /* A gate at twice the mains has two equal peaks a cycle, 32
             * bins apart: search only near where the drift says the
             * window should land. */
            const int32_t predict = last_lag_ + (n_ >= 2 ? (drift_ + (drift_ >= 0 ? 8 : -8)) / 16 : 0);
            const int32_t at = (predict % static_cast<int32_t>(kFoldBins) + static_cast<int32_t>(kFoldBins)) % static_cast<int32_t>(kFoldBins);
            r = fold_best_lag(avg_, live, lag, at, 12);
            /* nothing to align on: where the drift says (lag 0 is the first window's frame, which
             * blurred the average and moved the next search off); the drift stays as it was */
            if (r < 300) lag = at;
        }
        /* lag in -32..31 against the average (which stays in the frame of the
         * first window): grows by the drift each window. The drift is the
         * change from the last window, smoothed (1/16 bin units). */
        const int32_t sl = lag >= static_cast<int32_t>(kFoldBins / 2) ? lag - static_cast<int32_t>(kFoldBins) : lag;
        if (n_ && r >= 300) {
            int32_t d = sl - last_lag_;
            if (d >= static_cast<int32_t>(kFoldBins / 2)) d -= static_cast<int32_t>(kFoldBins);
            if (d < -static_cast<int32_t>(kFoldBins / 2)) d += static_cast<int32_t>(kFoldBins);
            drift_ = n_ < 2 ? d * 16 : drift_ + (d * 16 - drift_) / 4;
        }
        last_lag_ = sl;
        const uint16_t w = n_ < depth ? static_cast<uint16_t>(n_ + 1) : depth;
        for (size_t i = 0; i < kFoldBins; i++) {
            const int32_t x = static_cast<int32_t>(live[(i + lag) % kFoldBins]) * 16;
            acc_[i] = n_ ? acc_[i] + (x - acc_[i]) / w : x;
            avg_[i] = static_cast<int16_t>(acc_[i] / 16);
        }
        if (n_ < 0xFFFF) n_++;
        return r;
    }
    void get(int16_t* out) const {
        for (size_t i = 0; i < kFoldBins; i++) out[i] = avg_[i];
    }
    const int16_t* data() const { return avg_; }
    uint16_t windows() const { return n_; }
    /* Smoothed drift between successive windows, 1/16 bin a window. */
    int32_t drift_q4() const { return drift_; }
    /* Shift of the newest window against the average, -32..31 bins. */
    int32_t last_lag() const { return last_lag_; }

   private:
    int32_t acc_[kFoldBins]{}; /* cdB x 16 */
    int16_t avg_[kFoldBins]{}; /* acc_ / 16, the average as a fold */
    uint16_t n_{0};
    int32_t last_lag_{0}, drift_{0};
};

/* Mains frequency error from the drift between windows (FoldAverage::
 * drift_q4, 1/16 bin a window) over windows of window_ms -> milli-Hz. A source
 * faster than the nominal period lands a little earlier in the fold every
 * cycle: f - f_nominal = -d / 64 cycles per window. */
inline int32_t fold_freq_error_mhz(int32_t drift_q4, uint32_t window_ms) {
    if (!window_ms) return 0;
    return static_cast<int32_t>(-static_cast<int64_t>(drift_q4) * 1000000 / (16 * static_cast<int64_t>(kFoldBins) * window_ms));
}

struct FoldShape {
    int16_t contrast_cdb; /* strongest bin over the median */
    uint8_t peaks;        /* separate peaks >= min_cdb over the median, >= 4 bins apart */
    uint8_t peak_bin[4];  /* the strongest up to four, by bin */
    uint8_t width_bins;   /* bins of the strongest peak within 3 dB of its top */
};

/* Shape of a fold: how many bursts a mains cycle and how sharp; v: kFoldBins
 * of work space. One arcing
 * source on 60 Hz mains shows 2 peaks 32 bins apart (120 a second); more
 * pairs mean more sources. */
inline FoldShape fold_shape(const int16_t* f, int16_t min_cdb, int16_t* v) {
    FoldShape s{0, 0, {0, 0, 0, 0}, 0};
    for (size_t i = 0; i < kFoldBins; i++) v[i] = f[i];
    /* median by insertion sort on a copy */
    for (size_t i = 1; i < kFoldBins; i++)
        for (size_t j = i; j > 0 && v[j - 1] > v[j]; j--) {
            const int16_t t = v[j];
            v[j] = v[j - 1];
            v[j - 1] = t;
        }
    const int32_t med = (v[kFoldBins / 2 - 1] + v[kFoldBins / 2]) / 2;
    int32_t top = INT32_MIN;
    size_t top_i = 0;
    for (size_t i = 0; i < kFoldBins; i++)
        if (f[i] > top) top = f[i], top_i = i;
    s.contrast_cdb = static_cast<int16_t>(top - med > 32000 ? 32000 : top - med);
    /* local maxima (circular) over the bar, merged when closer than 4 bins */
    uint8_t found[kFoldBins / 4];
    size_t nf = 0;
    for (size_t i = 0; i < kFoldBins; i++) {
        const int32_t x = f[i];
        if (x - med < min_cdb) continue;
        bool is_max = true;
        for (int d = -3; d <= 3 && is_max; d++) {
            if (!d) continue;
            const int32_t y = f[(i + kFoldBins + d) % kFoldBins];
            if (y > x || (y == x && d < 0)) is_max = false;
        }
        if (is_max && nf < sizeof(found)) found[nf++] = static_cast<uint8_t>(i);
    }
    s.peaks = static_cast<uint8_t>(nf);
    /* the strongest four */
    for (size_t k = 0; k < 4 && k < nf; k++) {
        size_t bi = k;
        for (size_t j = k + 1; j < nf; j++)
            if (f[found[j]] > f[found[bi]]) bi = j;
        const uint8_t t = found[k];
        found[k] = found[bi];
        found[bi] = t;
        s.peak_bin[k] = found[k];
    }
    /* width of the top peak at -3 dB */
    uint8_t w = 1;
    for (size_t d = 1; d < kFoldBins / 2; d++) {
        if (f[(top_i + d) % kFoldBins] >= top - 300)
            w++;
        else
            break;
    }
    for (size_t d = 1; d < kFoldBins / 2; d++) {
        if (f[(top_i + kFoldBins - d) % kFoldBins] >= top - 300)
            w++;
        else
            break;
    }
    s.width_bins = w;
    return s;
}
/* With its own work array (host tools; the M0 passes a member instead: 128
 * bytes is a lot of its event handlers' stack). */
inline FoldShape fold_shape(const int16_t* f, int16_t min_cdb) {
    int16_t v[kFoldBins];
    return fold_shape(f, min_cdb, v);
}

} /* namespace rfi */

#endif /*__RFI_FOLD_HPP__*/
