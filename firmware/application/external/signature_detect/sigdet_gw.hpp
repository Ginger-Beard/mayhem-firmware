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

/* HackRF Pro: the receiver's I/Q pairing slip ("stage A") seen in the app's own sweeps.
 *
 * A half-band decimator stage of the FPGA feeds I and Q through one filter in turn and pairs
 * the outputs again by a flop in a reset-less clock domain. Slipped by one output, the stage
 * delivers (Q[k], I[k+1]): at output rate fs a carrier at slice offset +f comes out at +f
 * scaled by sin(pi f / fs) and at -f (its mirror about the tune centre) scaled by
 * cos(pi f / fs). So in a slipped receiver the mirror of a carrier always stands
 * cot^2(pi f / fs) above it (0 dB at fs/4, +10.7 dB at 0.094 fs, -8.3 dB at the slice edge,
 * 0.375 fs), or as far as the floor lets it near the tune, where the carrier itself sinks
 * into the floor; a slip in an earlier stage puts the mirror higher still. Only a gateware
 * load clears it (radio::reload_gateware).
 *
 * The check needs no sweep time of its own. In the looks right after a gateware load (healthy
 * by construction) learn() collects, per band, up to kPairs strong carriers (>= kRefDb over the
 * floor) whose mirror point is in the band, in the same slice and quiet (>= kQuietDb below the
 * carrier) and for which the slipped prediction stands >= kSepDb above that quiet level; each
 * learning look adds the pairs it finds (the first look after a class change or an image
 * restart can find none). Every later look of the band is then checked: a pair is "image" when
 * its mirror stands within kTolDb of the prediction. A look is IMAGE when >= kMinImage pairs
 * are image and they are >= 3/4 of the pairs whose carrier is still there (either point within
 * kGoneDb of the learnt carrier); CLEAN when none is. A new emitter on one or two mirror points
 * is not enough. The app only logs the verdict (kRun IMAGE looks in a row): its recovery is a
 * timed gateware load, which does not depend on this check.
 *
 * Integer math only (M0, no FPU); host-testable: no firmware headers. */

#ifndef __SIGDET_GW_HPP__
#define __SIGDET_GW_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace gw {

/* Where the points of one band's look are (spec_an::Sweep's plan and params). */
struct Geometry {
    uint64_t start{0};      /* frequency of point 0 */
    uint64_t span{0};       /* point n-1 - point 0 */
    uint16_t points{0};     /* n */
    int64_t f_bin0{0};      /* frequency of global FFT bin 0 */
    uint32_t slice_hz{0};   /* one tune's width (bins_per_slice * fs / N) */
    uint32_t centre_off{0}; /* slice start -> its tune (-bin_first * fs / N) */
    uint32_t fs{0};         /* sample rate of the slices */
};

constexpr int16_t kRefDb = 1500;   /* cdB over the floor: a carrier that can be a reference */
constexpr int16_t kQuietDb = 1400; /* learnt mirror at least this far below its carrier */
constexpr int16_t kSepDb = 600;    /* prediction - tolerance at least this far above the learnt mirror */
constexpr int16_t kTolDb = 400;    /* a mirror this close below the prediction (or above it) counts */
constexpr int16_t kGoneDb = 800;   /* the carrier (either point) this far below its learnt level: not evaluable */
constexpr size_t kPairs = 6;
constexpr uint8_t kRun = 3;      /* IMAGE looks in a row of one band: logged */
constexpr uint8_t kMinImage = 3; /* image pairs a look needs to be IMAGE */

/* 10 log10 sin^2(pi u) and cos^2(pi u) in cdB for u = i / 64 (i = 1..24: u up to the slice
 * edge, 0.375). */
constexpr int16_t kSin2[25] = {-32767, -2618, -2017, -1667, -1420, -1229, -1074, -945, -834, -738, -653, -578, -511,
                               -450, -395, -346, -301, -260, -224, -190, -160, -133, -109, -88, -69};
constexpr int16_t kCos2[25] = {0, -1, -4, -9, -17, -26, -38, -52, -69, -88, -109, -133, -160,
                               -190, -224, -260, -301, -346, -395, -450, -511, -578, -653, -738, -834};
constexpr int16_t kNoiseDb = 300; /* a point with nothing in it reads about this over the floor */

/* The slipped receiver's mirror - carrier (cdB) for a carrier `over` the floor at u = i / 64:
 * mirror at over + cos^2, carrier at over + sin^2 but not below the floor's own reading. */
inline int16_t slipped_d(int16_t over, uint8_t i) {
    const int32_t c = over + kSin2[i];
    const int32_t m = over + kCos2[i];
    return static_cast<int16_t>(m - (c > kNoiseDb ? c : kNoiseDb));
}

struct Pair {
    uint16_t ref{0};  /* the carrier's point */
    uint16_t mir{0};  /* its mirror's point about the slice's tune centre */
    int16_t law{0};   /* slipped prediction, mirror - carrier (cdB; slipped_d) */
    int16_t base{0};  /* learnt (healthy) mirror - carrier (cdB) */
    int16_t level{0}; /* learnt carrier level (cdB) */
};

struct Band {
    Pair p[kPairs]{};
    uint8_t n{0};
    bool learnt{false};
    uint8_t run{0};   /* IMAGE looks in a row */
    uint8_t looks{0}; /* learning looks */
    uint32_t key{0};  /* the geometry it was learnt on */
};

enum class Verdict : uint8_t { None,
                               Clean,
                               Image };

struct Result {
    Verdict v{Verdict::None};
    uint8_t eval{0};  /* pairs whose carrier is still there */
    uint8_t image{0}; /* ... of them with the slipped mirror */
};

inline uint32_t geometry_key(const Geometry& g) {
    uint32_t h = static_cast<uint32_t>(g.start / 1000) * 2654435761u;
    h ^= static_cast<uint32_t>(g.span / 1000) * 40503u;
    h ^= (static_cast<uint32_t>(g.points) << 16) ^ (g.fs / 1000);
    return h | 1u;
}

/* Frequency of point x (as spec_an::Sweep::point_freq). */
inline uint64_t point_hz(const Geometry& g, uint32_t x) {
    return g.points > 1 ? g.start + (g.span * x) / (g.points - 1u) : g.start;
}

/* The mirror point of x about its slice's tune centre, and the slipped prediction; false when
 * the mirror is outside the band or the slice, too near the tune (DC) or the slice edge. */
inline bool mirror_of(const Geometry& g, uint32_t x, uint16_t& mir, uint8_t& iu) {
    if (g.points < 8 || g.span == 0 || g.slice_hz == 0 || g.fs == 0) return false;
    const int64_t f = static_cast<int64_t>(point_hz(g, x));
    const int64_t rel = f - g.f_bin0;
    if (rel < 0) return false;
    const int64_t s = rel / g.slice_hz;
    const int64_t tune = g.f_bin0 + s * static_cast<int64_t>(g.slice_hz) + g.centre_off;
    const int64_t off = f - tune;
    const int64_t a = off < 0 ? -off : off;
    const int64_t i = (a * 64 + g.fs / 2) / g.fs; /* |f| / fs in 1/64 steps */
    if (i < 2 || i > 24) return false;              /* near DC, or past the slice edge */
    const int64_t m = 2 * tune - f;
    if (m < g.f_bin0 || (m - g.f_bin0) / g.slice_hz != s) return false; /* another slice */
    const int64_t rm = m - static_cast<int64_t>(g.start);
    if (rm < 0) return false;
    const uint64_t xm = (static_cast<uint64_t>(rm) * (g.points - 1u) + g.span / 2) / g.span;
    if (xm >= g.points) return false;
    const int64_t dx = static_cast<int64_t>(xm) - static_cast<int64_t>(x);
    if (dx > -3 && dx < 3) return false;
    mir = static_cast<uint16_t>(xm);
    iu = static_cast<uint8_t>(i);
    return true;
}

inline int16_t max3(const int16_t* v, uint16_t n, uint16_t x) {
    int16_t m = v[x];
    if (x > 0 && v[x - 1] > m) m = v[x - 1];
    if (x + 1u < n && v[x + 1] > m) m = v[x + 1];
    return m;
}

/* Add the pairs of a look taken on a healthy receiver to the band's (a band of another
 * geometry starts afresh). floor(x): the floor at point x (cdB). */
template <class Floor>
inline void learn(Band& b, const Geometry& g, const int16_t* v, Floor floor) {
    const uint32_t key = geometry_key(g);
    if (!b.learnt || b.key != key) {
        b = Band{};
        b.key = key;
        b.learnt = true;
    }
    if (b.looks < 255) b.looks++;
    const uint16_t n = g.points;
    for (uint16_t x = 1; x + 1u < n; x++) {
        const int16_t over = static_cast<int16_t>(v[x] - floor(x));
        if (over < kRefDb || v[x] < v[x - 1] || v[x] < v[x + 1]) continue;
        uint16_t mir;
        uint8_t iu;
        if (!mirror_of(g, x, mir, iu)) continue;
        const int16_t base = static_cast<int16_t>(max3(v, n, mir) - v[x]);
        if (base > -kQuietDb) continue; /* mirror not quiet */
        const int16_t law = slipped_d(over, iu);
        if (law - kTolDb < base + kSepDb) continue; /* prediction too near it */
        bool known = false; /* from an earlier look */
        for (size_t j = 0; j < b.n; j++)
            if (b.p[j].ref + 3u > x && x + 3u > b.p[j].ref) known = true;
        if (known) continue;
        /* keep the strongest kPairs */
        size_t k = b.n;
        if (b.n == kPairs) {
            size_t w = 0;
            for (size_t j = 1; j < kPairs; j++)
                if (b.p[j].level - floor(b.p[j].ref) < b.p[w].level - floor(b.p[w].ref)) w = j;
            if (b.p[w].level - floor(b.p[w].ref) >= over) continue;
            k = w;
        } else {
            b.n++;
        }
        b.p[k] = Pair{x, mir, law, base, v[x]};
    }
}

/* Check a look of the band. A look of another geometry checks nothing. */
inline Result check(Band& b, const Geometry& g, const int16_t* v) {
    Result r{};
    if (!b.learnt || b.key != geometry_key(g)) return r;
    const uint16_t n = g.points;
    for (size_t j = 0; j < b.n; j++) {
        const Pair& p = b.p[j];
        const int16_t c = max3(v, n, p.ref), m = max3(v, n, p.mir);
        if ((c > m ? c : m) < p.level - kGoneDb) continue; /* the carrier is gone */
        r.eval++;
        const int16_t d = static_cast<int16_t>(m - c);
        if (d >= p.law - kTolDb) r.image++;
    }
    if (r.image >= kMinImage && 4u * r.image >= 3u * r.eval)
        r.v = Verdict::Image;
    else if (r.eval && r.image == 0)
        r.v = Verdict::Clean;
    if (r.v == Verdict::Image) {
        if (b.run < 255) b.run++;
    } else if (r.v == Verdict::Clean) {
        b.run = 0;
    }
    return r;
}

}  // namespace gw
}  // namespace sigdet

#endif /*__SIGDET_GW_HPP__*/
