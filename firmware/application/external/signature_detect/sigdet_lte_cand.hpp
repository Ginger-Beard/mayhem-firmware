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
constexpr uint32_t kAliasKhz = 950;   /* a PSS alias lies within 60 subcarriers (900 kHz) of its carrier, its place rounded to
                                       * the park's 100 kHz grid; two LTE carriers are never this close (the narrowest
                                       * occupies 1.08 MHz) */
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

/* A park on candidate i found an LTE PSS (root) at f_khz that another candidate already named holds: the same
 * carrier (within 100 kHz), or a Zadoff-Chu alias of it (the same root within kAliasKhz: the analyser's refinement
 * finds the carrier itself when it is on the park's symbol grid; this covers the parks where it is not). Candidate
 * i then only follows it, never a second name. What this can cost: nothing real (two LTE carriers' centres are at
 * least 1.08 MHz apart); but an alias named first (in no park on the carrier's symbol grid) would keep the
 * carrier's own name away until the alias's refresh parks find the carrier. */
inline bool named_elsewhere(const Table& t, int i, uint8_t root, uint32_t f_khz) {
    for (size_t k = 0; k < t.n; k++) {
        const Cand& c = t.c[k];
        if (static_cast<int>(k) == i || c.state != NAMED) continue;
        const uint32_t d = dist(c.f_khz, f_khz);
        if (d <= 100 || (c.root == root && d <= kAliasKhz)) return true;
    }
    return false;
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

/* ------------------------------------------------------------ NR (15 kHz SCS) SS blocks
 * A line with nr=15: every park of the line also searches its capture for an NR SS block (PSDO,
 * sigdet_lte_park.hpp is_nr15: key A, the NR PSS and SSS structure at a raster point, no LTE PSS in the
 * park). A park that finds one gives its SS_REF (the park's centre + 100 kHz j + 50 kHz); here it must lie
 * on the sync raster below 3 GHz (38.101-1 5.4.3.1: N x 1200 kHz + M x 50 kHz, M = 1, 3, 5) with the SS
 * block inside the line's span. Band-specific GSCN subsets are not checked. NR candidates live in their own
 * table (the LTE table and its verdicts are unchanged) at their SS_REF; a park on one is centred 50 kHz
 * below it. An SS burst every 20 ms is in a 10.33 ms capture about half the time, so a park without one is
 * no evidence against: a pending candidate goes after kNrPendMiss such parks, a named one after
 * kNrNamedMiss. Named "NR" on two parks with the same SS_REF and PSS index. An LTE PSS in a park on it, or
 * an LTE candidate pending or named within kDssKhz (a DSS carrier's NR overlay: the carrier is LTE, with an
 * NR note), keeps the name away. */
constexpr uint32_t kDssKhz = 9000;    /* an LTE carrier's half width at most (20 MHz: +-9 MHz occupied) */
constexpr uint8_t kNrPendMiss = 5;    /* parks without the SS block before a pending NR candidate goes */
constexpr uint8_t kNrNamedMiss = 6;   /* ... and a named one */
constexpr uint32_t kNrRefreshS = 30;  /* a named NR candidate is parked again (its SS block is in half the parks) */
constexpr uint32_t kNrRetryS = 20;    /* ... and sooner after a park without it (never more than one park in a few:
                                       * the scan and the LTE candidates keep their turns) */
/* A named NR candidate's list entry is refreshed by every park that leaves it named, its SS block caught or not
 * (a park without it is no evidence against): parked at least every kNrRefreshS, it outlives no entry. Refreshed
 * only when the SS block was caught, two parks in a row without it (~50-60 s with the other turns) outlasted the
 * entry's kListS: it lapsed and was announced again at the next sighting while the candidate stayed named. */
constexpr uint32_t kListS = 60; /* a list entry not refreshed for this long expires (sigdet_model.hpp kExpireSeconds) */
static_assert(kNrRefreshS < kListS, "a named NR candidate is parked again within its list entry's life");

inline bool nr_raster_ok(uint32_t ss_khz, uint32_t lo_khz, uint32_t hi_khz) {
    if (ss_khz < 1850 || ss_khz >= 3000000) return false;
    const uint32_t m = (ss_khz - 50) % 1200;
    if (m != 0 && m != 100 && m != 200) return false;
    /* the SS block: subcarriers 0..239, SS_REF its 120th */
    return ss_khz >= lo_khz + 1800 && ss_khz + 1785 <= hi_khz;
}

/* 30 kHz SS blocks: above 3 GHz the raster is 3000 MHz + N x 1.44 MHz (38.101-1 5.4.3.1), below it as at 15 kHz;
 * the block (240 x 30 kHz) inside the line's span. */
inline bool nr30_raster_ok(uint32_t ss_khz, uint32_t lo_khz, uint32_t hi_khz) {
    bool on;
    if (ss_khz >= 3000000) {
        on = ss_khz <= 24250000 && (ss_khz - 3000000) % 1440 == 0;
    } else {
        const uint32_t m = ss_khz >= 50 ? (ss_khz - 50) % 1200 : 1;
        on = m == 0 || m == 100 || m == 200;
    }
    return on && ss_khz >= lo_khz + 3600 && ss_khz + 3570 <= hi_khz;
}

/* An LTE candidate pending or named within kDssKhz of f: an NR SS block there may be a DSS carrier's. */
inline bool lte_near(const Table& lte, uint32_t f_khz) {
    for (size_t i = 0; i < lte.n; i++)
        if ((lte.c[i].state == PENDING || lte.c[i].state == NAMED) && dist(lte.c[i].f_khz, f_khz) <= kDssKhz) return true;
    return false;
}

/* The NR candidate at ss_khz (exactly, any line's of the same SCS, same_kind(rule): one candidate an SS_REF), else a new IDLE one there (full:
 * in place of the IDLE one parked longest ago; none IDLE: -1). */
template <typename SameKind>
inline int adopt_nr(Table& t, uint8_t r, uint32_t ss_khz, SameKind same_kind) {
    int idle = -1;
    for (size_t i = 0; i < t.n; i++) {
        if (t.c[i].f_khz != ss_khz || !same_kind(t.c[i].rule)) continue;
        if (t.c[i].state != IDLE) return static_cast<int>(i); /* a live one first */
        if (idle < 0) idle = static_cast<int>(i);
    }
    if (idle >= 0) return idle;
    int at = -1;
    if (t.n < kMaxCand) {
        at = t.n++;
    } else {
        for (size_t i = 0; i < t.n; i++)
            if (t.c[i].state == IDLE && (at < 0 || t.c[i].last_s < t.c[at].last_s)) at = static_cast<int>(i);
        if (at < 0) return -1;
    }
    uint8_t slot = 0;
    for (bool clash = true; clash; slot++) {
        clash = false;
        for (size_t i = 0; i < t.n; i++) clash = clash || (static_cast<int>(i) != at && t.c[i].slot == slot);
        if (!clash) break;
    }
    Cand& c = t.c[at];
    c = Cand{};
    c.f_khz = ss_khz;
    c.rule = r;
    c.slot = slot;
    return at;
}

/* An NR candidate to park now (-1 none): a pending one, then a named one due (kNrRefreshS since its last
 * park, kNrRetryS after a park without its SS block). */
inline int pick_due_nr(const Table& t, uint32_t now_s) {
    for (size_t i = 0; i < t.n; i++)
        if (t.c[i].state == PENDING) return static_cast<int>(i);
    for (size_t i = 0; i < t.n; i++) {
        const Cand& c = t.c[i];
        if (c.state != NAMED) continue;
        const uint32_t age = c.last_s ? now_s - c.last_s : 0xFFFFFFFFu;
        if (age >= kNrRefreshS || (c.misses && age >= kNrRetryS)) return static_cast<int>(i);
    }
    return -1;
}

enum NrSeen : uint8_t {
    NR_NONE = 0, /* no SS block in this park's capture (not evidence against) */
    NR_SEEN = 1, /* an SS block on the raster at ss_khz with this PSS index */
    NR_LTE = 2,  /* an LTE PSS in the park: the carrier is LTE (or DSS) */
};

/* A park's outcome for NR candidate c (the one parked, or the one adopted at ss_khz). Returns the new state;
 * named_now: the second agreeing park. pad[0] holds "the pending place moved once". */
inline uint8_t verdict_nr(Cand& c, uint8_t seen, uint8_t root, uint32_t ss_khz, uint32_t now_s, bool& named_now) {
    named_now = false;
    c.last_s = now_s ? now_s : 1;
    const bool same = seen == NR_SEEN && c.root == root && c.f_khz == ss_khz;
    if (seen == NR_LTE) {
        c.state = IDLE;
        c.misses = 0;
        c.pad[0] = 0;
    } else if (seen == NR_SEEN && c.state == IDLE) {
        c.state = PENDING;
        c.misses = 0;
        c.pad[0] = 0;
        c.root = root;
        c.f_khz = ss_khz;
    } else if (same) {
        if (c.state == PENDING) named_now = true;
        c.state = NAMED;
        c.misses = 0;
    } else if (seen == NR_SEEN && c.state == PENDING && !c.pad[0]) {
        c.pad[0] = 1; /* another SS block (another cell's index, another raster point): pending there once */
        c.misses = 0;
        c.root = root;
        c.f_khz = ss_khz;
    } else if (seen == NR_SEEN && c.state == PENDING) {
        c.state = IDLE;
        c.misses = 0;
        c.pad[0] = 0;
    } else if (c.state != IDLE) {
        /* no SS block in this capture (or a named one's park showed another): counted */
        if (++c.misses >= (c.state == NAMED ? kNrNamedMiss : kNrPendMiss)) {
            c.state = IDLE;
            c.misses = 0;
            c.pad[0] = 0;
        }
    }
    return c.state;
}

}  // namespace ltecand
}  // namespace sigdet

namespace sigdet {
namespace ltecand {
inline int adopt_nr(Table& t, uint8_t r, uint32_t ss_khz) {
    return adopt_nr(t, r, ss_khz, [](uint8_t) { return true; });
}
}  // namespace ltecand
}  // namespace sigdet

#endif /*__SIGDET_LTE_CAND_HPP__*/
