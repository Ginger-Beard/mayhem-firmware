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

/* Comb search of the Signature Detect interference scan, shared with RFI
 * Hunt's comb measurement (rfi_comb.hpp). Moved here unchanged from
 * sigdet_scan.cpp (ScanEngine::find_lines and ScanEngine::fit_comb): the
 * limits that were scan_tune constants are now arguments whose defaults are
 * those constants, so the scan behaves exactly as before. Header only,
 * integer only, no ChibiOS (host tested).
 *
 * Levels are 0.5 dB steps (uint8, as the scan keeps its looks), positions
 * 1/16 point.
 *   comb_find_lines(): narrow prominent lines of one window: from the dB mean
 *     of the looks (continuous lines), or from their max hold, keeping only
 *     the lines that are not on in every look (pulsed ones). A line: >= 6 dB
 *     over the floor, a local maximum 6 dB over the lower of its two flanks
 *     (+-1..2 points), at most 3 points within 6 dB of its peak; its position
 *     from a parabola through the peak and its neighbours. At most
 *     kCombMaxLines (the strongest).
 *   comb_fit(): the regular grid that holds most of the lines: from each line
 *     and the spacing to its next or second next, the grid is grown outwards
 *     (2, 5, 12 places, then everything) and refitted by least squares, every
 *     tooth within 6/16 point of it (a harmonic comb is exactly periodic).
 *     Kept when it has >= 6 teeth, they fill >= 70 % of the grid places
 *     between the first and the last, the median level step between
 *     neighbour teeth is <= 6 dB, and the spacing is 3 points .. window / 5. */

#ifndef __SIGDET_COMB_HPP__
#define __SIGDET_COMB_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {

constexpr size_t kCombMaxLines = 40;

struct CombLine {
    uint32_t p16; /* position, 1/16 point */
    uint8_t ex;   /* over floor, 0.5 dB */
    uint8_t duty; /* % of looks >= floor + 6 dB */
    bool pulsed;  /* from the max hold, not always on */
};

struct CombFit {
    bool ok;
    bool pulsed;
    uint32_t sp16;    /* spacing, 1/16 point */
    uint32_t first16; /* first tooth */
    uint16_t teeth;   /* matched */
    uint16_t places;  /* grid places from first to last */
    uint8_t level;    /* mean tooth over floor, 0.5 dB */
    uint8_t step;     /* median neighbour step, 0.5 dB */
    uint8_t duty;     /* mean of the teeth's duty, % */
    uint32_t sp256;   /* spacing, 1/256 point (the fit's own precision; RFI Hunt) */
};

/* Line limits (0.5 dB units, points); the defaults are the scan's. */
struct CombLineLimits {
    uint8_t occ_mean{12};  /* a line from the mean: >= floor + 6 dB; a look counts as on at this */
    uint8_t occ_look{20};  /* a pulsed line from the max hold: >= floor + 10 dB */
    uint8_t line_prom{12}; /* 6 dB over the lower of its two flanks */
    uint8_t line_max_w{3}; /* at most 3 points within 6 dB of its peak */
};

/* Grid limits; the defaults are the scan's. */
struct CombFitLimits {
    uint8_t min_teeth{6};
    int32_t tol{6};         /* a tooth within 6/16 point of the fitted grid */
    uint8_t always_pct{75}; /* teeth on in >= 75 % of looks: continuous, else pulsed */
    uint8_t fill_pct{70};   /* matched teeth / grid places between first and last */
    uint8_t step_db{12};    /* median level step between neighbour teeth <= 6 dB */
    uint16_t min_sp16{48};  /* spacing >= 3 points */
    uint8_t span_div{5};    /* spacing <= window / 5 */
};

namespace comb_detail {

inline uint8_t sub0(int32_t a, int32_t b) {
    const int32_t d = a - b;
    return static_cast<uint8_t>(d < 0 ? 0 : (d > 255 ? 255 : d));
}

/* A comb grid: place k at (a256 + k x d256) / 16, in the lines' 1/16 point
 * units (1/256 point keeps the fitted spacing's fraction). 32 bit: positions
 * stay under 320 x 256 (the M0 divides 64 bit numbers slowly). */
struct Grid {
    int32_t a256, d256;
};

/* Lines within `radius` places of place 0 and `tol` (1/16 point) of their
 * place; idx gets the place or INT16_MIN. Returns the number matched. */
inline size_t grid_match(const CombLine* L, size_t n, const Grid& g, int32_t radius, int32_t tol, int16_t* idx) {
    size_t matched = 0;
    int32_t prev = INT32_MIN;
    for (size_t m = 0; m < n; m++) {
        idx[m] = INT16_MIN;
        const int32_t off = static_cast<int32_t>(L[m].p16) * 16 - g.a256;
        const int32_t k = (off >= 0 ? off + g.d256 / 2 : off - g.d256 / 2) / g.d256;
        if (k > radius || k < -radius || k == prev) continue;
        const int32_t r = off - k * g.d256;
        if ((r < 0 ? -r : r) > tol * 16) continue;
        idx[m] = static_cast<int16_t>(k);
        prev = k;
        matched++;
    }
    return matched;
}

/* Least squares place -> position over the matched lines. */
inline bool grid_fit(const CombLine* L, size_t n, const int16_t* idx, Grid& g) {
    int64_t m = 0, sn = 0, sp = 0;
    for (size_t i = 0; i < n; i++)
        if (idx[i] != INT16_MIN) {
            m++;
            sn += idx[i];
            sp += L[i].p16;
        }
    if (m < 2) return false;
    int64_t snn = 0, snp = 0;
    for (size_t i = 0; i < n; i++)
        if (idx[i] != INT16_MIN) {
            const int64_t dn = idx[i] * m - sn;
            const int64_t dp = static_cast<int64_t>(L[i].p16) * m - sp;
            snn += dn * dn;
            snp += dn * dp;
        }
    if (!snn) return false;
    const int64_t d256 = (16 * snp + snn / 2) / snn;
    if (d256 <= 0 || d256 > INT32_MAX / 4) return false;
    g.d256 = static_cast<int32_t>(d256);
    g.a256 = static_cast<int32_t>((16 * sp - d256 * sn) / m);
    return true;
}

}  // namespace comb_detail

/* Lines of one window of `points` points over `looks` looks. mean(x) and
 * look(l, x) give 0.5 dB levels, floor(x) the floor there. out holds
 * kCombMaxLines; the lines come out sorted by position. */
template <class Mean, class Look, class Floor>
size_t comb_find_lines(size_t points, size_t looks, Mean mean, Look look, Floor floor_at, bool pulsed, CombLine* out, const CombLineLimits& k = CombLineLimits{}) {
    using comb_detail::sub0;
    size_t n = 0;
    if (!looks) return 0;
    auto v = [&](size_t x) -> uint8_t {
        if (!pulsed) return mean(x);
        uint8_t m = 0;
        for (size_t l = 0; l < looks; l++)
            if (look(l, x) > m) m = look(l, x);
        return m;
    };
    for (size_t x = 1; x + 1 < points; x++) {
        const uint8_t b = v(x);
        const uint8_t fl = floor_at(x);
        const uint8_t e = sub0(b, fl);
        if (e < (pulsed ? k.occ_look : k.occ_mean)) continue;
        const uint8_t a = v(x - 1), c = v(x + 1);
        if (b < a || b <= c) continue;
        const uint8_t left = x >= 2 ? (a < v(x - 2) ? a : v(x - 2)) : a;
        const uint8_t right = x + 2 < points ? (c < v(x + 2) ? c : v(x + 2)) : c;
        const uint8_t flank = left > right ? left : right;
        if (sub0(b, flank) < k.line_prom) continue;
        /* Narrow: at most line_max_w points within 6 dB of the peak. */
        size_t wl = x, wr = x;
        while (wl > 0 && v(wl - 1) + k.line_prom > b) wl--;
        while (wr + 1 < points && v(wr + 1) + k.line_prom > b) wr++;
        if (wr - wl + 1 > k.line_max_w) continue;
        uint8_t mn = 255, on = 0;
        for (size_t l = 0; l < looks; l++) {
            if (look(l, x) < mn) mn = look(l, x);
            on += sub0(look(l, x), fl) >= k.occ_mean;
        }
        if (pulsed && sub0(mn, fl) >= k.occ_mean) continue; /* always on: a continuous line */
        /* Parabolic peak: delta = (a - c) / (2 (a - 2b + c)), 1/16 point. */
        const int32_t den = static_cast<int32_t>(a) - 2 * b + c;
        int32_t d16 = den ? (8 * (static_cast<int32_t>(a) - c)) / den : 0;
        if (d16 > 8) d16 = 8;
        if (d16 < -8) d16 = -8;
        const CombLine ln{static_cast<uint32_t>(static_cast<int32_t>(x) * 16 + d16), e, static_cast<uint8_t>(on * 100u / looks), pulsed};
        if (n < kCombMaxLines) {
            out[n++] = ln;
        } else {
            size_t wi = 0;
            for (size_t i = 1; i < n; i++)
                if (out[i].ex < out[wi].ex) wi = i;
            if (ln.ex > out[wi].ex) out[wi] = ln;
        }
    }
    for (size_t i = 1; i < n; i++)
        for (size_t j = i; j > 0 && out[j - 1].p16 > out[j].p16; j--) {
            const CombLine t = out[j];
            out[j] = out[j - 1];
            out[j - 1] = t;
        }
    return n;
}

/* The best comb grid over lines L[0..n) (sorted, n <= kCombMaxLines) of a
 * window of `points` points: most teeth, then the narrower extent. */
inline CombFit comb_fit(const CombLine* L, size_t n, uint16_t points, bool pulsed, const CombFitLimits& k = CombFitLimits{}) {
    using namespace comb_detail;
    CombFit best{};
    if (n < k.min_teeth) return best;
    if (n > kCombMaxLines) n = kCombMaxLines;
    const uint32_t max_sp = static_cast<uint32_t>(points) * 16u / k.span_div;
    int16_t idx[kCombMaxLines];
    for (size_t i = 0; i + 1 < n; i++) {
        for (size_t step = 1; step <= 2 && i + step < n; step++) {
            const uint32_t d = (L[i + step].p16 - L[i].p16) / static_cast<uint32_t>(step);
            if (d < k.min_sp16 || d > max_sp) continue;
            /* Grow the grid outwards from line i, refitting as it goes: a
             * harmonic comb is exactly periodic, so every tooth must sit
             * within tol of the fitted grid. */
            Grid g{static_cast<int32_t>(L[i].p16) * 16, static_cast<int32_t>(d) * 16};
            static constexpr int32_t kRadius[] = {2, 5, 12, 1000};
            size_t matched = 0;
            bool ok = true;
            for (size_t round = 0; round < 4 && ok; round++) {
                matched = grid_match(L, n, g, kRadius[round], round ? k.tol : k.tol + 2, idx);
                if (round < 3) ok = grid_fit(L, n, idx, g);
            }
            if (!ok || matched < k.min_teeth) continue;
            const uint32_t sp16 = static_cast<uint32_t>((g.d256 + 8) / 16);
            if (sp16 < k.min_sp16 || sp16 > max_sp) continue;
            int32_t nmin = INT32_MAX, nmax = INT32_MIN;
            for (size_t m = 0; m < n; m++)
                if (idx[m] != INT16_MIN) {
                    if (idx[m] < nmin) nmin = idx[m];
                    if (idx[m] > nmax) nmax = idx[m];
                }
            const uint16_t places = static_cast<uint16_t>(nmax - nmin + 1);
            if (matched * 100u < k.fill_pct * static_cast<uint32_t>(places)) continue;
            if (matched < best.teeth || (matched == best.teeth && places >= best.places)) continue;

            /* Levels: mean, and the median step between neighbour teeth. */
            uint32_t lev = 0, duty = 0;
            uint8_t steps[kCombMaxLines];
            size_t ns = 0;
            int32_t last_k = INT32_MIN;
            uint8_t last_ex = 0;
            for (size_t m = 0; m < n; m++) {
                if (idx[m] == INT16_MIN) continue;
                lev += L[m].ex;
                duty += L[m].duty;
                if (last_k != INT32_MIN && idx[m] == last_k + 1) steps[ns++] = static_cast<uint8_t>(L[m].ex > last_ex ? L[m].ex - last_ex : last_ex - L[m].ex);
                last_k = idx[m];
                last_ex = L[m].ex;
            }
            uint8_t med = 0;
            if (ns) {
                for (size_t a = 1; a < ns; a++)
                    for (size_t b = a; b > 0 && steps[b - 1] > steps[b]; b--) {
                        const uint8_t t = steps[b];
                        steps[b] = steps[b - 1];
                        steps[b - 1] = t;
                    }
                med = steps[ns / 2];
            }
            if (med > k.step_db) continue;
            const int32_t first = (g.a256 + nmin * g.d256 + 8) / 16;
            best.ok = true;
            best.duty = static_cast<uint8_t>(duty / matched);
            best.pulsed = pulsed || best.duty < k.always_pct;
            best.sp16 = sp16;
            best.first16 = static_cast<uint32_t>(first < 0 ? 0 : first);
            best.teeth = static_cast<uint16_t>(matched);
            best.places = places;
            best.level = static_cast<uint8_t>(lev / matched);
            best.step = med;
            best.sp256 = static_cast<uint32_t>(g.d256);
        }
    }
    return best;
}

} /* namespace sigdet */

#endif /*__SIGDET_COMB_HPP__*/
