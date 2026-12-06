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

/* Survey screen logic of the RFI Hunt app: noise floor of a sweep, the
 * emissions above it, and per point live / max-hold / min-hold / occupancy.
 * Points are centi-dBFS (spec_an display points). Integer only, no UI
 * (host tested).
 *
 * Floor, FCME (forward consecutive mean excision): start from the lowest
 * 10 % of the points, then repeatedly keep every point under T x the mean
 * power of the kept set, up to 16 times or until the set stops changing. T =
 * -ln(P_FA): 4.6 for 1 % false alarms (+6.6 dB), 6.9 for 0.1 % (+8.4 dB).
 * The threshold for emissions is T x the final mean. Floor, ITU "80 %"
 * method (fallback): the mean power of the lowest 20 % of the points, the
 * threshold a fixed margin over it. Both run in kSegments segments of the
 * sweep, the floor interpolated between their centres, so a sloping front
 * end response does not hide emissions at the low end. */

#ifndef __RFI_FLOOR_HPP__
#define __RFI_FLOOR_HPP__

#include <cstddef>
#include <cstdint>

#include "rfi_math.hpp"

namespace ui::external_app::rfi_hunt {

enum class FloorMethod : uint8_t {
    Fcme1 = 0, /* FCME, 1 % false alarms */
    Fcme01,    /* FCME, 0.1 % */
    Itu80,     /* lowest 20 % mean + margin */
};

constexpr size_t kFloorSegments = 4;
constexpr size_t kSurveyMaxPoints = 240;

/* Mean power (linear) of points v[idx[0..n)], relative to ref, as cdB. */
inline int32_t mean_power_cdb(const int16_t* v, const uint16_t* idx, size_t n, int32_t ref) {
    if (!n) return ref;
    uint64_t s = 0;
    for (size_t i = 0; i < n; i++) s += cdb_to_lin_q8(v[idx[i]] - ref);
    return ref + lin_q8_to_cdb(static_cast<uint32_t>(s / n));
}

/* Sorts idx[0..n) by v ascending (insertion sort: n <= 240, called a few
 * times a second). */
inline void sort_by_level(const int16_t* v, uint16_t* idx, size_t n) {
    for (size_t i = 1; i < n; i++)
        for (size_t j = i; j > 0 && v[idx[j - 1]] > v[idx[j]]; j--) {
            const uint16_t t = idx[j];
            idx[j] = idx[j - 1];
            idx[j - 1] = t;
        }
}

struct FloorResult {
    int32_t floor_cdb;  /* noise floor */
    int32_t thresh_cdb; /* detection threshold */
};

/* Floor of one segment v[0..n) (n <= kSurveyMaxPoints); work holds n
 * indices. margin_cdb: the ITU method's margin. */
inline FloorResult segment_floor(const int16_t* v, size_t n, FloorMethod m, int32_t margin_cdb, uint16_t* work) {
    FloorResult r{-12000, -12000};
    if (!n) return r;
    for (size_t i = 0; i < n; i++) work[i] = static_cast<uint16_t>(i);
    sort_by_level(v, work, n);
    const int32_t ref = v[work[0]];
    if (m == FloorMethod::Itu80) {
        size_t k = n / 5;
        if (!k) k = 1;
        r.floor_cdb = mean_power_cdb(v, work, k, ref);
        r.thresh_cdb = r.floor_cdb + margin_cdb;
        return r;
    }
    const int32_t t_cdb = m == FloorMethod::Fcme01 ? 839 : 663; /* 10 log10(6.9), 10 log10(4.6) */
    size_t k = n / 10;
    if (k < 2) k = n < 2 ? n : 2;
    int32_t mean = mean_power_cdb(v, work, k, ref);
    for (int it = 0; it < 16; it++) {
        const int32_t th = mean + t_cdb;
        /* work is sorted: the kept set is a prefix */
        size_t nk = 0;
        while (nk < n && v[work[nk]] < th) nk++;
        if (nk < 2) nk = k;
        const bool same = nk == k;
        k = nk;
        mean = mean_power_cdb(v, work, k, ref);
        if (same) break;
    }
    r.floor_cdb = mean;
    r.thresh_cdb = mean + t_cdb;
    return r;
}

/* Floor and threshold per point (interpolated between segment centres). */
inline void sweep_floor(const int16_t* v, size_t n, FloorMethod m, int32_t margin_cdb, uint16_t* work, int16_t* floor_out, int16_t* thresh_out) {
    if (!n) return;
    FloorResult seg[kFloorSegments];
    size_t centre[kFloorSegments];
    const size_t segs = n >= 4 * kFloorSegments ? kFloorSegments : 1;
    for (size_t s = 0; s < segs; s++) {
        const size_t a = n * s / segs, b = n * (s + 1) / segs;
        seg[s] = segment_floor(v + a, b - a, m, margin_cdb, work);
        centre[s] = (a + b) / 2;
    }
    for (size_t i = 0; i < n; i++) {
        size_t s = 0;
        while (s + 1 < segs && i > centre[s + 1]) s++;
        int32_t f, t;
        if (segs == 1 || i <= centre[0]) {
            f = seg[0].floor_cdb;
            t = seg[0].thresh_cdb;
        } else if (s + 1 >= segs) {
            f = seg[segs - 1].floor_cdb;
            t = seg[segs - 1].thresh_cdb;
        } else {
            const int32_t span = static_cast<int32_t>(centre[s + 1] - centre[s]);
            const int32_t x = static_cast<int32_t>(i - centre[s]);
            f = seg[s].floor_cdb + (seg[s + 1].floor_cdb - seg[s].floor_cdb) * x / span;
            t = seg[s].thresh_cdb + (seg[s + 1].thresh_cdb - seg[s].thresh_cdb) * x / span;
        }
        floor_out[i] = static_cast<int16_t>(f);
        thresh_out[i] = static_cast<int16_t>(t);
    }
}

struct Emission {
    uint16_t first, last; /* points */
    uint16_t peak;        /* point of the maximum */
    int16_t peak_cdb;     /* level at the peak (of the trace judged) */
    int16_t snr_cdb;      /* peak over the floor there */
    int16_t swing_cdb;    /* max-hold minus min-hold at the peak: intermittency */
    uint8_t occ_pct;      /* sweeps with the peak point over the threshold */
};

constexpr int16_t kIntermittentCdb = 1000; /* max - min >= 10 dB: intermittent */

/* Emissions: runs of points over the threshold (gaps of one point bridged),
 * strongest SNR first, at most max_out. lvl: the trace judged (max-hold is
 * the natural one for pulsed signals); maxh / minh / hits for the swing and
 * occupancy (any may be nullptr). */
inline size_t find_emissions(const int16_t* lvl, const int16_t* floor, const int16_t* thresh, size_t n, const int16_t* maxh, const int16_t* minh, const uint16_t* hits, uint16_t sweeps, Emission* out, size_t max_out) {
    size_t no = 0;
    size_t i = 0;
    while (i < n) {
        if (lvl[i] < thresh[i]) {
            i++;
            continue;
        }
        Emission e{static_cast<uint16_t>(i), static_cast<uint16_t>(i), static_cast<uint16_t>(i), lvl[i], 0, 0, 0};
        size_t j = i;
        while (j + 1 < n && (lvl[j + 1] >= thresh[j + 1] || (j + 2 < n && lvl[j + 2] >= thresh[j + 2]))) {
            j++;
            if (lvl[j] > e.peak_cdb) e.peak_cdb = lvl[j], e.peak = static_cast<uint16_t>(j);
        }
        e.last = static_cast<uint16_t>(j);
        e.snr_cdb = static_cast<int16_t>(e.peak_cdb - floor[e.peak]);
        if (maxh && minh && maxh[e.peak] != INT16_MIN && minh[e.peak] != INT16_MIN) {
            int32_t sw = 0;
            for (size_t k = e.first; k <= e.last; k++) {
                const int32_t d = maxh[k] - minh[k];
                if (d > sw) sw = d;
            }
            e.swing_cdb = static_cast<int16_t>(sw > 32000 ? 32000 : sw);
        }
        if (hits && sweeps) e.occ_pct = static_cast<uint8_t>(static_cast<uint32_t>(hits[e.peak]) * 100 / sweeps);
        /* keep the strongest max_out, sorted by SNR */
        size_t pos = no;
        while (pos > 0 && out[pos - 1].snr_cdb < e.snr_cdb) pos--;
        if (pos < max_out) {
            const size_t last = no < max_out ? no : max_out - 1;
            for (size_t k = last; k > pos; k--) out[k] = out[k - 1];
            out[pos] = e;
            if (no < max_out) no++;
        }
        i = j + 1;
    }
    return no;
}

/* Per point traces of the survey: live (the last sweep), max-hold, min-hold
 * and occupancy (sweeps over the threshold). */
struct SurveyTraces {
    int16_t live[kSurveyMaxPoints];
    int16_t maxh[kSurveyMaxPoints];
    int16_t minh[kSurveyMaxPoints];
    int16_t floor[kSurveyMaxPoints];
    int16_t thresh[kSurveyMaxPoints];
    uint16_t hits[kSurveyMaxPoints];
    uint16_t work[kSurveyMaxPoints];
    uint16_t points;
    uint16_t sweeps;

    void reset(uint16_t n) {
        points = n > kSurveyMaxPoints ? kSurveyMaxPoints : n;
        sweeps = 0;
        for (size_t i = 0; i < kSurveyMaxPoints; i++) {
            live[i] = maxh[i] = minh[i] = INT16_MIN;
            floor[i] = thresh[i] = -12000;
            hits[i] = 0;
        }
    }
    /* Max / min holds only (after a mode change the occupancy restarts too). */
    void reset_holds() {
        for (size_t i = 0; i < points; i++) maxh[i] = minh[i] = live[i];
        sweeps = 0;
        for (size_t i = 0; i < points; i++) hits[i] = 0;
    }
    void add_sweep(const int16_t* pts, FloorMethod m, int32_t margin_cdb) {
        for (size_t i = 0; i < points; i++) {
            const int16_t v = pts[i];
            live[i] = v;
            if (maxh[i] == INT16_MIN || v > maxh[i]) maxh[i] = v;
            if (minh[i] == INT16_MIN || v < minh[i]) minh[i] = v;
        }
        sweep_floor(live, points, m, margin_cdb, work, floor, thresh);
        for (size_t i = 0; i < points; i++)
            if (live[i] >= thresh[i] && hits[i] < 0xFFFF) hits[i]++;
        if (sweeps < 0xFFFF) sweeps++;
    }
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_FLOOR_HPP__*/
