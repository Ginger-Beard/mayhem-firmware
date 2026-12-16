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

/* Where the LTE parks go (a class's LTE lines, sigdet_sig.hpp): candidate
 * carrier centres from the sweep, and which one is parked next. The park
 * itself (PSDO, sigdet_lte_park.hpp) finds the PSS within +-300 kHz of the
 * centre it is given, so the sweep only has to place the centre that well.
 *
 * From one dwell of a band covering an LTE line's lo..hi: each point's mean
 * level (absolute, cdB); the band's floor is its 10th percentile; a run of
 * points 8 dB over it is occupied. An LTE carrier occupies 0.9 of its
 * channel (1.08, 2.7, 4.5, 9, 13.5, 18 MHz) around its centre, symmetric
 * (the DC subcarrier is the centre). A run of one of those widths (within a
 * point and 300 kHz) gives one candidate, its middle. Other runs (carriers
 * side by side with no dip the sweep resolves, or partly hidden) give their
 * middle (up to 20 MHz) and the centres a 5 / 10 / 15 / 20 MHz carrier would
 * have against either edge. Centres on the 100 kHz raster, within lo..hi.
 *
 * Cost, honestly: one park (~1 s with both image switches) per candidate per
 * round; a clean carrier is one candidate, a run of abutting carriers up to
 * nine. The table holds kMaxCand; a centre unseen in kUnseenDrop dwells and
 * never named leaves it. Header only, no ChibiOS (host tested). */

#ifndef __SIGDET_LTE_CAND_HPP__
#define __SIGDET_LTE_CAND_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace ltecand {

constexpr size_t kMaxCand = 8;
constexpr uint32_t kSameKhz = 250;    /* two centres this close are one candidate */
constexpr uint32_t kHeldKhz = 450;    /* ... and this close to one whose PSS was found (the park searches +-300 kHz) */
constexpr int16_t kOccCdb = 800;      /* occupied: 8 dB over the band's floor */
constexpr uint8_t kUnseenDrop = 6;    /* dwells without it before an unnamed candidate goes */
constexpr uint32_t kRefreshS = 40;    /* a named carrier is parked again within this (a listed entry lasts 60 s) */
constexpr size_t kMaxPer = 9;         /* centres a run gives at most */

enum State : uint8_t {
    IDLE = 0,
    PENDING = 1, /* one park with both keys: parked again next, named if the second agrees */
    NAMED = 2,
};

struct Cand {
    uint32_t f_khz;  /* the park's centre: the sweep's estimate, then where the PSS was found */
    uint32_t last_s; /* its last park (uptime s), 0 never */
    uint8_t rule;    /* the class's LTE line */
    uint8_t state;
    uint8_t root;    /* the PSS root (N_ID_2) of PENDING / NAMED */
    uint8_t misses;  /* NAMED: parks in a row without both keys; PENDING: 1 once the pending place moved */
    uint8_t unseen;  /* the rule's dwells in a row without this centre */
    uint8_t slot;    /* the list entry's key byte (stable while it lives) */
    uint8_t pad[2];
};
static_assert(sizeof(Cand) == 16, "Cand");

struct Table {
    Cand c[kMaxCand]{};
    uint8_t n{0};
    uint8_t cursor{0};
    void clear() {
        n = 0;
        cursor = 0;
    }
};

inline uint32_t round100(uint32_t khz) {
    return (khz + 50u) / 100u * 100u;
}
inline uint32_t dist(uint32_t a, uint32_t b) {
    return a > b ? a - b : b - a;
}

/* Centres from one dwell. level(x): the point's mean level (cdB), freq(x): its frequency (kHz), x < npts;
 * step_khz the point spacing. Writes at most cap centres (kHz) in lo..hi into out; returns how many. */
template <typename Level, typename Freq>
size_t centres(Level level, Freq freq, size_t npts, uint32_t step_khz, uint32_t lo_khz, uint32_t hi_khz, uint32_t* out, size_t cap) {
    if (npts < 8 || !cap) return 0;
    /* the floor: the 10th percentile, by bisection over the levels (no copy) */
    int32_t a = level(0), b = level(0);
    for (size_t x = 1; x < npts; x++) {
        const int32_t v = level(x);
        if (v < a) a = v;
        if (v > b) b = v;
    }
    const size_t want = npts / 10 + 1;
    while (a < b) {
        const int32_t mid = a + (b - a) / 2;
        size_t below = 0;
        for (size_t x = 0; x < npts; x++) below += level(x) <= mid ? 1u : 0u;
        if (below >= want)
            b = mid;
        else
            a = mid + 1;
    }
    const int32_t thr = a + kOccCdb;
    static constexpr uint32_t kStd[6] = {1080, 2700, 4500, 9000, 13500, 18000};
    static constexpr uint32_t kEdge[4] = {2250, 4500, 6750, 9000};
    const uint32_t tol = step_khz + 300;
    size_t n = 0;
    auto put = [&](uint32_t f) {
        f = round100(f);
        if (f < lo_khz || f > hi_khz) return;
        for (size_t i = 0; i < n; i++)
            if (dist(out[i], f) <= kSameKhz) return;
        if (n < cap) out[n++] = f;
    };
    size_t x = 0;
    while (x < npts) {
        if (level(x) < thr) {
            x++;
            continue;
        }
        const size_t xa = x;
        while (x < npts && level(x) >= thr) x++;
        const size_t xb = x - 1;
        if (xa == 0 || xb == npts - 1) continue; /* runs into the band's edge: its true width is unknown */
        const uint32_t ea = freq(xa) - step_khz / 2, eb = freq(xb) + step_khz / 2;
        const uint32_t w = eb - ea;
        if (w + tol < kStd[0]) continue;
        bool std_width = false;
        for (uint32_t s : kStd) std_width = std_width || dist(w, s) <= tol;
        const uint32_t mid = ea + w / 2;
        if (std_width) {
            put(mid);
            continue;
        }
        if (w <= 20000) put(mid);
        for (uint32_t h : kEdge) {
            if (2 * h + 500 > w) break;
            put(ea + h);
            put(eb - h);
        }
    }
    return n;
}

/* One dwell's centres for rule r: seen ones stay (an idle one moves to the new estimate), new ones join,
 * unnamed ones unseen for kUnseenDrop dwells go. */
inline void merge(Table& t, uint8_t r, const uint32_t* f, size_t nf) {
    bool used[kMaxPer * 2] = {};
    for (size_t i = 0; i < t.n; i++) {
        Cand& c = t.c[i];
        if (c.rule != r) continue;
        bool seen = false;
        const uint32_t near = c.state == IDLE ? kSameKhz : kHeldKhz;
        for (size_t k = 0; k < nf && k < sizeof(used); k++) {
            if (dist(f[k], c.f_khz) <= near) {
                seen = true;
                used[k] = true;
                if (c.state == IDLE) c.f_khz = f[k];
            }
        }
        if (seen)
            c.unseen = 0;
        else if (c.unseen < 255)
            c.unseen++;
    }
    /* the unnamed that have not been seen for a while go */
    size_t w = 0;
    for (size_t i = 0; i < t.n; i++) {
        const Cand& c = t.c[i];
        if (c.rule == r && c.state != NAMED && c.unseen >= kUnseenDrop) continue;
        t.c[w++] = c;
    }
    t.n = static_cast<uint8_t>(w);
    if (t.cursor >= t.n) t.cursor = 0;
    for (size_t k = 0; k < nf && k < sizeof(used); k++) {
        if (used[k] || t.n >= kMaxCand) continue;
        bool near = false;
        for (size_t i = 0; i < t.n; i++) near = near || dist(t.c[i].f_khz, f[k]) <= (t.c[i].state == IDLE ? kSameKhz : kHeldKhz);
        if (near) continue;
        /* the lowest list key byte no live candidate has (a key reused while its entry is listed would let
         * another candidate's verdict touch that entry) */
        uint8_t slot = 0;
        for (bool clash = true; clash; slot++) {
            clash = false;
            for (size_t i = 0; i < t.n; i++) clash = clash || t.c[i].slot == slot;
            if (!clash) break;
        }
        Cand& c = t.c[t.n++];
        c = Cand{};
        c.f_khz = f[k];
        c.rule = r;
        c.slot = slot;
    }
}

/* A candidate that must be parked next (-1 none): a PENDING one, then a NAMED one due for its refresh. */
inline int pick_due(const Table& t, uint32_t now_s) {
    for (size_t i = 0; i < t.n; i++)
        if (t.c[i].state == PENDING) return static_cast<int>(i);
    for (size_t i = 0; i < t.n; i++)
        if (t.c[i].state == NAMED && (!t.c[i].last_s || now_s - t.c[i].last_s >= kRefreshS)) return static_cast<int>(i);
    return -1;
}

/* The candidate to park next (-1 none): pick_due's, then the others in turn. */
inline int pick(Table& t, uint32_t now_s) {
    if (!t.n) return -1;
    const int due = pick_due(t, now_s);
    if (due >= 0) return due;
    if (t.cursor >= t.n) t.cursor = 0;
    const int i = t.cursor;
    t.cursor = static_cast<uint8_t>((t.cursor + 1) % t.n);
    return i;
}

/* The next point of a raster scan of lo..hi (an LTE line's scan=, kHz): the sweep's centres miss carriers
 * that fill the band edge to edge, so the line's whole span is also parked in turn, step kHz apart (the
 * park searches +-300 kHz: a step of 600 covers it). next: the scan's state (0 = start). */
inline uint32_t scan_next(uint32_t& next, uint32_t lo_khz, uint32_t hi_khz, uint32_t step_khz) {
    if (next < lo_khz || next > hi_khz || !step_khz) next = lo_khz;
    const uint32_t f = next;
    next += step_khz ? step_khz : 1;
    return f;
}

/* A scan park found both keys at located_khz: the candidate it belongs to (one within kHeldKhz, any rule's
 * entry for rule r), else a new IDLE one there (the table full: in place of the IDLE one parked longest ago;
 * none IDLE: -1). The caller then gives it the park's verdict, as for a park on a candidate (an IDLE one
 * becomes PENDING: parked again next, named if the second park agrees). */
inline int adopt(Table& t, uint8_t r, uint32_t located_khz) {
    for (size_t i = 0; i < t.n; i++)
        if (t.c[i].rule == r && dist(t.c[i].f_khz, located_khz) <= kHeldKhz) return static_cast<int>(i);
    int at = -1;
    if (t.n < kMaxCand) {
        at = t.n++;
    } else {
        for (size_t i = 0; i < t.n; i++)
            if (t.c[i].state == IDLE && (at < 0 || t.c[i].last_s < t.c[at].last_s)) at = static_cast<int>(i);
        if (at < 0) return -1;
    }
    /* the lowest key byte no other live candidate has (see merge) */
    uint8_t slot = 0;
    for (bool clash = true; clash; slot++) {
        clash = false;
        for (size_t i = 0; i < t.n; i++) clash = clash || (static_cast<int>(i) != at && t.c[i].slot == slot);
        if (!clash) break;
    }
    Cand& c = t.c[at];
    c = Cand{};
    c.f_khz = located_khz;
    c.rule = r;
    c.slot = slot;
    if (t.cursor >= t.n) t.cursor = 0;
    return at;
}

/* A park's verdict on candidate i: lte (both keys), its root and where the PSS was (located_khz). Returns
 * the new state; named_now: the second agreeing park (the entry is listed). */
inline uint8_t verdict(Cand& c, bool lte, uint8_t root, uint32_t located_khz, uint32_t now_s, bool& named_now) {
    named_now = false;
    c.last_s = now_s ? now_s : 1;
    if (lte) {
        if (c.state == NAMED) {
            c.misses = 0;
            c.f_khz = located_khz;
            c.root = root;
        } else if (c.state == PENDING && c.root == root && dist(c.f_khz, located_khz) <= 100) {
            c.state = NAMED;
            c.misses = 0;
            c.f_khz = located_khz;
            named_now = true;
        } else if (c.state == PENDING && !c.misses) {
            /* the second park disagrees: once, the newer place is pending instead (a park on a Zadoff-Chu
             * alias whole subcarriers off the carrier finds the true PSS when parked there) */
            c.misses = 1;
            c.root = root;
            c.f_khz = located_khz;
        } else if (c.state == PENDING) {
            c.state = IDLE; /* still disagreeing: back in turn with the others (no re-park loop) */
            c.misses = 0;
        } else {
            c.state = PENDING;
            c.misses = 0;
            c.root = root;
            c.f_khz = located_khz;
        }
    } else if (c.state == NAMED) {
        if (++c.misses >= 3) {
            c.state = IDLE;
            c.misses = 0;
        }
    } else {
        c.state = IDLE;
        c.misses = 0;
    }
    return c.state;
}

}  // namespace ltecand
}  // namespace sigdet

#endif /*__SIGDET_LTE_CAND_HPP__*/
