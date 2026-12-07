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

/* Comb measurement of the RFI Hunt Characterise screen: are there regularly
 * spaced lines around the target (a switching supply, an inverter, a charger,
 * a clocked network), how far apart, how many, how sure, and do they drift?
 * Integer only, fixed arrays, no UI (host tested).
 *
 * The line finder and the grid fit are Signature Detect's interference scan
 * comb search (common/sigdet_comb.hpp), with the scan's own limits. What is
 * new here is the geometry and the follow-up over time:
 *   - two narrow sweeps centred on the target, kLooks sweeps each (one
 *     dropped after each rate switch), as 0.5 dB levels:
 *       fine    400 kHz, 320 points 1.25 kHz apart (FFT 2048 at 2.5 MS/s):
 *               spacings 3.8 .. 80 kHz;
 *       coarse  2 MHz, 320 points 6.27 kHz apart (FFT 1024 at 5 MS/s):
 *               spacings 19 .. 400 kHz, and teeth up to ~6 kHz wide (a
 *               dithered or drifting supply's lines are humps in the fine one);
 *     the comb search needs 6 teeth filling 70 % of their grid, 3 points ..
 *     a fifth of the sweep apart, and keeps at most 40 lines a sweep, so under
 *     ~10 kHz in the fine sweep only the 40 strongest teeth count;
 *   - a snapshot is the pair; the fit of the two that agrees with the run so
 *     far is taken (the more precise when both do). A run is kSnaps
 *     snapshots, kSnapMs apart;
 *   - spacing: the mean of the accepted snapshots; drift of the spacing (max -
 *     min) and of one tooth, the one nearest the target in the first accepted
 *     sweep, followed from snapshot to snapshot (a move of more than half a
 *     spacing between two is taken as the next tooth, so the follow unwraps);
 *     drift is called when the tooth moved over half a point or the spacing
 *     over one point across the fitted span (its precision). A crystal clock
 *     (Ethernet) stays put; a switching supply moves with load and heat;
 *   - confidence 0..100: the median snapshot quality (teeth, fill of the grid,
 *     tooth level) times the share of snapshots that found the comb.
 * A single carrier, two carriers or noise have under 6 lines on a grid: no
 * comb. The comb is "measured absent" when fewer than half of the snapshots
 * of a finished run found one. */

#ifndef __RFI_COMB_HPP__
#define __RFI_COMB_HPP__

#include <cstddef>
#include <cstdint>

#include "sigdet_comb.hpp"

namespace ui::external_app::rfi_hunt {

namespace comb_tune {
constexpr size_t kPoints = 320;
constexpr size_t kLooks = 6; /* sweeps averaged per geometry and snapshot */
constexpr size_t kGeoms = 2; /* fine, coarse */
constexpr uint32_t kSpanHz[kGeoms] = {400000, 2000000};
constexpr uint16_t kAvg = 4;            /* FFTs power averaged per sweep */
constexpr uint8_t kSnaps = 8;           /* snapshots in a run */
constexpr uint32_t kSnapMs = 1250;      /* one snapshot started every 1.25 s: a run spans ~9 s */
constexpr uint8_t kSameTolPct = 5;      /* a snapshot within 5 % of the last accepted spacing: the same comb */
constexpr uint8_t kStableMin = 3;       /* tooth followed in 3 snapshots before "stable" can be said */
constexpr int32_t kU8OffsetCdb = 12800; /* 0.5 dB steps, 0 = -128 dBFS (as Signature Detect's scan) */
constexpr uint8_t kPieces = 8;          /* floor: lower quartile of each eighth ... */
constexpr uint8_t kFloorCap = 8;        /* ... at most 4 dB over the second lowest */
}  // namespace comb_tune

inline uint8_t comb_u8(int32_t cdb) {
    const int32_t v = (cdb + comb_tune::kU8OffsetCdb + 25) / 50;
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

/* One geometry's sweeps (in the M4 RAM the app borrows, Scratch). */
struct CombWork {
    uint8_t look[comb_tune::kLooks][comb_tune::kPoints];
    uint8_t mean[comb_tune::kPoints];
    uint8_t piece[comb_tune::kPieces];
    uint16_t points;
    uint8_t looks;

    void begin(uint16_t n) {
        points = n > comb_tune::kPoints ? static_cast<uint16_t>(comb_tune::kPoints) : n;
        looks = 0;
    }
    /* One sweep (centi-dBFS); true while more are wanted. */
    bool add(const int16_t* cdb, uint16_t n) {
        if (looks < comb_tune::kLooks) {
            for (size_t x = 0; x < points; x++) look[looks][x] = x < n ? comb_u8(cdb[x]) : 0;
            looks++;
        }
        return looks < comb_tune::kLooks;
    }

    /* Smallest v with at least q of mean[a .. a+n) <= v. */
    uint8_t quantile(size_t a, size_t n, size_t q) const {
        uint32_t lo = 0, hi = 255;
        while (lo < hi) {
            const uint32_t mid = (lo + hi) / 2;
            size_t c = 0;
            for (size_t i = 0; i < n; i++)
                if (mean[a + i] <= mid) c++;
            if (c >= q)
                hi = mid;
            else
                lo = mid + 1;
        }
        return static_cast<uint8_t>(lo);
    }
    /* Means of the looks and the floor (Signature Detect's scan method). */
    void prepare() {
        using namespace comb_tune;
        for (size_t x = 0; x < points; x++) {
            uint32_t s = 0;
            for (size_t l = 0; l < looks; l++) s += look[l][x];
            mean[x] = static_cast<uint8_t>(looks ? (s + looks / 2) / looks : 0);
        }
        const size_t pw = points / kPieces;
        uint8_t sorted[kPieces];
        for (size_t k = 0; k < kPieces; k++) {
            const size_t a = k * pw;
            const size_t n = (k + 1 == kPieces) ? points - a : pw;
            piece[k] = quantile(a, n, (n + 3) / 4);
            sorted[k] = piece[k];
        }
        for (size_t i = 1; i < kPieces; i++)
            for (size_t j = i; j > 0 && sorted[j - 1] > sorted[j]; j--) {
                const uint8_t t = sorted[j];
                sorted[j] = sorted[j - 1];
                sorted[j - 1] = t;
            }
        const uint32_t cap = sorted[1] + kFloorCap;
        for (size_t k = 0; k < kPieces; k++)
            if (piece[k] > cap) piece[k] = static_cast<uint8_t>(cap);
    }
    uint8_t floor_at(size_t x) const {
        using comb_tune::kPieces;
        const size_t pw = points / kPieces;
        const size_t half = pw / 2;
        if (x <= half) return piece[0];
        const size_t k = (x - half) / pw;
        if (k + 1 >= kPieces) return piece[kPieces - 1];
        const int32_t a = piece[k], b = piece[k + 1];
        const int32_t u = static_cast<int32_t>(x - half - k * pw);
        return static_cast<uint8_t>(a + ((b - a) * u + (b > a ? static_cast<int32_t>(pw) / 2 : -static_cast<int32_t>(pw) / 2)) / static_cast<int32_t>(pw));
    }
};

/* One geometry's result in a snapshot. */
struct CombSnap {
    bool ok;
    bool pulsed;       /* teeth not on in every sweep */
    uint8_t geom;      /* 0 fine, 1 coarse */
    uint8_t quality;   /* 0..100 */
    uint8_t level;     /* mean tooth over the floor, 0.5 dB */
    uint16_t teeth;    /* lines on the grid */
    uint16_t places;   /* grid places from the first tooth to the last */
    uint32_t sp_hz;    /* spacing */
    uint32_t tol_hz;   /* its precision: one point over the fitted span */
    uint32_t res_hz;   /* point spacing */
    uint64_t tooth_hz; /* the tooth nearest the target (0: none) */
};

/* Quality of one fit, 0..100: teeth (12 or more count fully) x fill of the
 * grid x tooth level (15 dB or more counts fully). */
inline uint8_t comb_quality(uint16_t teeth, uint16_t places, uint8_t level) {
    if (!teeth || !places) return 0;
    const uint32_t t = teeth >= 12 ? 100u : teeth * 100u / 12u;
    const uint32_t f = teeth >= places ? 100u : teeth * 100u / places;
    const uint32_t l = level >= 30 ? 100u : level * 100u / 30u;
    return static_cast<uint8_t>(t * f * l / 10000u);
}

/* The comb in one geometry's sweeps: start_hz / span_hz as swept (point x at
 * start + x span / (points - 1)), target_hz the tooth to report. */
inline CombSnap comb_analyse(CombWork& w, uint64_t start_hz, uint64_t span_hz, uint8_t geom, uint64_t target_hz) {
    CombSnap r{};
    r.geom = geom;
    if (w.points < 16 || !w.looks || !span_hz) return r;
    w.prepare();
    const uint64_t den = static_cast<uint64_t>(w.points - 1);
    r.res_hz = static_cast<uint32_t>((span_hz + den / 2) / den);
    sigdet::CombLine lines[sigdet::kCombMaxLines];
    auto mean = [&w](size_t x) { return w.mean[x]; };
    auto look = [&w](size_t l, size_t x) { return w.look[l][x]; };
    auto fl = [&w](size_t x) { return w.floor_at(x); };
    size_t n = sigdet::comb_find_lines(w.points, w.looks, mean, look, fl, false, lines);
    sigdet::CombFit fit = sigdet::comb_fit(lines, n, w.points, false);
    if (!fit.ok && w.looks > 1) {
        n = sigdet::comb_find_lines(w.points, w.looks, mean, look, fl, true, lines);
        fit = sigdet::comb_fit(lines, n, w.points, true);
    }
    if (!fit.ok || fit.places < 2) return r;
    r.ok = true;
    r.pulsed = fit.pulsed;
    r.teeth = fit.teeth;
    r.places = fit.places;
    r.level = fit.level;
    r.quality = comb_quality(fit.teeth, fit.places, fit.level);
    /* spacing from the fit's 1/256 point */
    r.sp_hz = static_cast<uint32_t>((static_cast<uint64_t>(fit.sp256) * span_hz + den * 128) / (den * 256));
    r.tol_hz = static_cast<uint32_t>(span_hz / (den * (fit.places - 1u)));
    if (!r.tol_hz) r.tol_hz = 1;
    /* the line on the grid nearest the target */
    const int64_t t16 = static_cast<int64_t>(target_hz > start_hz ? target_hz - start_hz : 0) * 16 * static_cast<int64_t>(den) / static_cast<int64_t>(span_hz);
    const uint32_t gtol = fit.sp16 / 8 > 8 ? fit.sp16 / 8 : 8;
    const uint32_t last16 = fit.first16 + (fit.places - 1u) * fit.sp16;
    int64_t best = -1, bd = INT64_MAX;
    for (size_t i = 0; i < n; i++) {
        const uint32_t p = lines[i].p16;
        if (p + gtol < fit.first16 || p > last16 + gtol) continue;
        const uint32_t m = (p + fit.sp16 - fit.first16) % fit.sp16;
        if (m > gtol && fit.sp16 - m > gtol) continue;
        const int64_t d = static_cast<int64_t>(p) - t16;
        const int64_t ad = d < 0 ? -d : d;
        if (ad < bd) {
            bd = ad;
            best = p;
        }
    }
    if (best >= 0) r.tooth_hz = start_hz + static_cast<uint64_t>((static_cast<uint64_t>(best) * span_hz + den * 8) / (den * 16));
    return r;
}

enum CombState : uint8_t {
    CS_NONE,   /* not measured */
    CS_RUN,    /* measuring, nothing found yet */
    CS_FOUND,  /* a comb (provisional while the run goes on) */
    CS_ABSENT, /* a finished run found none */
};

struct CombResult {
    uint8_t state; /* CombState */
    bool done;     /* the run finished (or was stopped with 2 snapshots or more) */
    bool pulsed;
    bool drift_known;
    bool drifting;
    uint8_t conf;  /* 0..100 */
    uint8_t level; /* mean tooth over the floor, 0.5 dB */
    uint8_t snaps, found;
    uint16_t lines;
    uint32_t sp_hz;
    uint32_t drift_sp_hz;   /* spacing max - min */
    uint32_t drift_line_hz; /* followed tooth max - min */
    uint32_t tol_hz, res_hz;
    uint64_t tooth_hz; /* the followed tooth, last seen */
    uint32_t secs;     /* first to last snapshot */
};

/* The snapshots of one run. */
class CombRun {
   public:
    void reset() { *this = CombRun{}; }
    uint8_t snaps() const { return snaps_; }

    /* One snapshot: the geometries' results, at t_ms. */
    void add(const CombSnap* s, size_t n, uint32_t t_ms) {
        using namespace comb_tune;
        if (!snaps_) t_first_ = t_ms;
        t_last_ = t_ms;
        if (snaps_ < 255) snaps_++;
        const CombSnap* pick = nullptr;
        if (!found_) {
            for (size_t i = 0; i < n; i++) {
                if (!s[i].ok) continue;
                if (!pick) {
                    pick = &s[i];
                } else if (agree(pick->sp_hz, s[i].sp_hz, pick->tol_hz > s[i].tol_hz ? pick->tol_hz : s[i].tol_hz)) {
                    if (s[i].tol_hz < pick->tol_hz) pick = &s[i];
                } else if (s[i].quality > pick->quality) {
                    pick = &s[i];
                }
            }
            if (pick) geom_ = pick->geom;
        } else {
            /* the same comb: the followed geometry first, else the other */
            for (size_t i = 0; i < n; i++) {
                if (!s[i].ok || !same(s[i].sp_hz)) continue;
                if (!pick || s[i].geom == geom_) pick = &s[i];
            }
        }
        if (!pick) return;
        found_++;
        sp_last_ = pick->sp_hz;
        sp_sum_ += pick->sp_hz;
        if (found_ == 1 || pick->sp_hz < sp_min_) sp_min_ = pick->sp_hz;
        if (found_ == 1 || pick->sp_hz > sp_max_) sp_max_ = pick->sp_hz;
        if (pick->teeth > teeth_) teeth_ = pick->teeth;
        level_ = pick->level;
        pulsed_ = pick->pulsed;
        if (found_ <= kSnaps) q_[found_ - 1] = pick->quality;
        /* the spacing's precision, from every pick sp_min_ / sp_max_ took (either geometry, with
         * or without a tooth): the coarsest of them, so their spread is not read as drift */
        if (pick->tol_hz > tol_) tol_ = pick->tol_hz;
        if (pick->geom != geom_ || !pick->tooth_hz) return;
        res_ = pick->res_hz;
        if (!followed_) {
            line_last_ = pick->tooth_hz;
            line_cum_ = line_min_ = line_max_ = 0;
        } else {
            int64_t d = static_cast<int64_t>(pick->tooth_hz) - static_cast<int64_t>(line_last_);
            const int64_t sp = pick->sp_hz;
            if (sp > 0) {
                /* into (-sp/2, sp/2]: the next tooth is not a move */
                while (d > sp / 2) d -= sp;
                while (d <= -sp / 2) d += sp;
            }
            line_cum_ += d;
            if (line_cum_ < line_min_) line_min_ = line_cum_;
            if (line_cum_ > line_max_) line_max_ = line_cum_;
            line_last_ = pick->tooth_hz;
        }
        if (followed_ < 255) followed_++;
    }

    CombResult result(bool done) const {
        using namespace comb_tune;
        CombResult r{};
        r.done = done;
        r.snaps = snaps_;
        r.found = found_;
        r.secs = snaps_ ? (t_last_ - t_first_) / 1000 : 0;
        if (!found_) {
            r.state = done ? (snaps_ ? CS_ABSENT : CS_NONE) : CS_RUN;
            return r;
        }
        if (done && found_ * 2u < snaps_) {
            r.state = CS_ABSENT;
            return r;
        }
        r.state = CS_FOUND;
        r.sp_hz = static_cast<uint32_t>((sp_sum_ + found_ / 2) / found_);
        r.lines = teeth_;
        r.level = level_;
        r.pulsed = pulsed_;
        r.tol_hz = tol_;
        r.res_hz = res_;
        r.tooth_hz = line_last_;
        /* median quality of the accepted snapshots x their share */
        uint8_t q[kSnaps];
        const size_t nq = found_ < kSnaps ? found_ : kSnaps;
        for (size_t i = 0; i < nq; i++) q[i] = q_[i];
        for (size_t i = 1; i < nq; i++)
            for (size_t j = i; j > 0 && q[j - 1] > q[j]; j--) {
                const uint8_t t = q[j];
                q[j] = q[j - 1];
                q[j - 1] = t;
            }
        const uint32_t med = q[nq / 2];
        r.conf = static_cast<uint8_t>(med * found_ / snaps_);
        r.drift_sp_hz = sp_max_ - sp_min_;
        r.drift_line_hz = followed_ ? static_cast<uint32_t>(line_max_ - line_min_) : 0;
        const bool sp_moves = found_ >= 2 && r.drift_sp_hz > tol_;
        const bool line_moves = followed_ >= 2 && static_cast<uint64_t>(r.drift_line_hz) * 2 > res_;
        r.drifting = sp_moves || line_moves;
        r.drift_known = r.drifting || followed_ >= kStableMin;
        return r;
    }

   private:
    uint8_t snaps_{0}, found_{0}, followed_{0};
    uint8_t geom_{0};
    bool pulsed_{false};
    uint8_t level_{0};
    uint16_t teeth_{0};
    uint32_t sp_last_{0}, sp_min_{0}, sp_max_{0}, tol_{0}, res_{0};
    uint64_t sp_sum_{0};
    uint64_t line_last_{0};
    int64_t line_cum_{0}, line_min_{0}, line_max_{0};
    uint8_t q_[comb_tune::kSnaps]{};
    uint32_t t_first_{0}, t_last_{0};

    static bool agree(uint32_t a, uint32_t b, uint32_t tol) {
        const uint32_t d = a > b ? a - b : b - a;
        return d <= 2 * tol + (a > b ? a : b) / 100;
    }
    bool same(uint32_t sp) const {
        const uint32_t d = sp > sp_last_ ? sp - sp_last_ : sp_last_ - sp;
        return static_cast<uint64_t>(d) * 100 <= static_cast<uint64_t>(sp_last_) * comb_tune::kSameTolPct;
    }
};

/* Hz as up to 4 significant digits: "640", "9.975k", "61.03k", "128.4k",
 * "1.234M". Returns the length (b holds at least 8). */
inline size_t comb_hz_text(char* b, size_t cap, uint32_t hz) {
    char t[16];
    size_t n = 0;
    auto put_int = [&t, &n](uint32_t v) {
        char d[12];
        size_t k = 0;
        do {
            d[k++] = static_cast<char>('0' + v % 10);
            v /= 10;
        } while (v);
        while (k) t[n++] = d[--k];
    };
    if (hz < 1000) {
        put_int(hz);
    } else {
        /* 4 significant digits: fewer decimals while the rounded whole part
         * outgrows them (99.996k -> 100.0k, 999.96k -> 1.000M) */
        bool mega = hz >= 1000000;
        uint32_t dec = 3, scale = 1000, whole = 0, frac = 0;
        for (;;) {
            const uint32_t unit = mega ? 1000000u : 1000u;
            const uint64_t v = (static_cast<uint64_t>(hz) * scale + unit / 2) / unit;
            whole = static_cast<uint32_t>(v / scale);
            frac = static_cast<uint32_t>(v % scale);
            const uint32_t digits = whole >= 100 ? 3 : (whole >= 10 ? 2 : 1);
            if (whole >= 1000 && !mega) {
                mega = true;
                dec = 3;
                scale = 1000;
                continue;
            }
            if (digits + dec <= 4 || dec == 0) break;
            dec--;
            scale /= 10;
        }
        put_int(whole);
        if (dec) {
            t[n++] = '.';
            for (uint32_t d = scale / 10; d; d /= 10) t[n++] = static_cast<char>('0' + (frac / d) % 10);
        }
        t[n++] = mega ? 'M' : 'k';
    }
    if (!cap) return 0;
    size_t m = n < cap - 1 ? n : cap - 1;
    for (size_t i = 0; i < m; i++) b[i] = t[i];
    b[m] = 0;
    return m;
}

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_COMB_HPP__*/
