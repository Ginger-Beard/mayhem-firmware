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

/* The receiver's own lines as a text file on the SD card
 * (/SIGDET/ARTEFACT.TXT, read by test builds when the Debug view's Meas box
 * is ticked), and their reduction to one measure park's compact descriptor
 * (fv::ArtefactSpec, sigdet_feature.hpp). The text form is the PC
 * descriptor's (mayhem-build sigid_host sigid_artefacts.hpp), restricted to
 * at most two decimals so the M0 parses it in integers:
 *
 *   dc[,<half_hz>]                   the receiver LO's own line
 *   rf,<hz>,<half_hz>[,fs=<rate>]    a line at <hz> from the tuned frequency
 *   rfabs,<hz>,<half_hz>             a line at an absolute frequency
 *   clock,<hz>,<half_hz>             every harmonic of a clock
 *   mod,<base_hz>,<tol_hz>,<kmax>[,fs=<rate>]   a modulation-spectrum line and its harmonics
 *
 * fs=<rate> on any entry: only for that input rate. '#' starts a comment. A
 * line that does not parse is skipped and counted.
 * The PC descriptor was measured on zero-IF recordings (the LO at the tuned
 * frequency); the measure park tunes the LO lo_off_hz away from the park
 * frequency (-1 MHz: the target at +fs/4), so its LO line is converted like
 * an absolute line there (outside every park band: it drops out). fs= is the
 * park's input rate (1 MHz / R, the M4's R for the request's width).
 * Integer only, no heap, no statics. */

#ifndef __SIGDET_ART_TEXT_HPP__
#define __SIGDET_ART_TEXT_HPP__

#include <cstddef>
#include <cstdint>

#include "sigdet_feature.hpp"

namespace sigdet {
namespace art {

constexpr int kLines = 12; /* entries kept (the PC file has 9) */

enum Kind : uint8_t { K_DC = 1,
                      K_RF,
                      K_RFABS,
                      K_CLOCK,
                      K_MOD };

/* One entry: hz (Hz; mod: centi-Hz), half (Hz; mod: tolerance in centi-Hz),
 * fs (0 = every input rate), kmax (mod). */
struct Line {
    int64_t hz;
    uint32_t fs;
    uint32_t half;
    uint8_t kind;
    uint8_t kmax;
};

struct File {
    uint8_t n;    /* entries */
    uint8_t bad;  /* lines that did not parse */
    uint8_t lost; /* entries beyond kLines */
    Line l[kLines];
};

namespace detail {
/* "[-]digits[.d[d]]" as an integer in hundredths; false on anything else */
inline bool num100(const char*& p, const char* e, int64_t& out) {
    while (p < e && (*p == ' ' || *p == '\t')) ++p;
    bool neg = false;
    if (p < e && (*p == '-' || *p == '+')) neg = *p++ == '-';
    int64_t v = 0;
    int nd = 0;
    while (p < e && *p >= '0' && *p <= '9') {
        if (++nd > 12) return false;
        v = v * 10 + (*p++ - '0');
    }
    int nf = 0;
    if (p < e && *p == '.') {
        ++p;
        while (p < e && *p >= '0' && *p <= '9') {
            if (++nf > 2) return false;
            v = v * 10 + (*p++ - '0');
        }
    }
    if (nd + nf == 0) return false;
    for (; nf < 2; ++nf) v *= 10;
    while (p < e && (*p == ' ' || *p == '\t')) ++p;
    out = neg ? -v : v;
    return true;
}
inline bool word(const char* p, const char* e, const char* w) {
    for (; *w; ++w, ++p)
        if (p >= e || *p != *w) return false;
    return p == e;
}
}  // namespace detail

/* One line of the file (without its '\n'). */
inline void parse_line(const char* s, size_t n, File& f) {
    using namespace detail;
    const char* e = s + n;
    for (const char* q = s; q < e; ++q)
        if (*q == '#' || *q == '\r') {
            e = q;
            break;
        }
    while (s < e && (*s == ' ' || *s == '\t')) ++s;
    while (e > s && (e[-1] == ' ' || e[-1] == '\t')) --e;
    if (s == e) return;
    const char* k = s;
    while (s < e && *s != ',') ++s;
    const char* ke = s;
    while (ke > k && (ke[-1] == ' ' || ke[-1] == '\t')) --ke;
    int64_t v[3] = {0, 0, 0};
    int nv = 0;
    int64_t fs = 0;
    bool ok = true;
    while (ok && s < e && *s == ',') {
        ++s;
        while (s < e && *s == ' ') ++s;
        if (e - s >= 3 && s[0] == 'f' && s[1] == 's' && s[2] == '=') {
            s += 3;
            ok = num100(s, e, fs) && fs > 0;
        } else if (nv < 3) {
            ok = num100(s, e, v[nv++]);
        } else {
            ok = false;
        }
        if (ok && s < e && *s != ',') ok = false;
    }
    Line x{};
    x.fs = static_cast<uint32_t>(fs / 100);
    if (ok && fs % 100) ok = false;
    if (ok && word(k, ke, "dc") && nv <= 1) {
        x.kind = K_DC;
        x.half = nv ? static_cast<uint32_t>((v[0] + 99) / 100) : 0;
        ok = v[0] >= 0;
    } else if (ok && (word(k, ke, "rf") || word(k, ke, "rfabs") || word(k, ke, "clock")) && nv == 2) {
        x.kind = word(k, ke, "rf") ? K_RF : (word(k, ke, "rfabs") ? K_RFABS : K_CLOCK);
        /* Hz rounded half away from zero, half widths rounded up (the mask is never narrower) */
        x.hz = v[0] >= 0 ? (v[0] + 50) / 100 : -((-v[0] + 50) / 100);
        x.half = static_cast<uint32_t>((v[1] + 99) / 100);
        ok = v[1] >= 0 && (x.kind == K_RF || v[0] > 0);
    } else if (ok && word(k, ke, "mod") && nv == 3) {
        x.kind = K_MOD;
        x.hz = v[0];   /* centi-Hz */
        x.half = static_cast<uint32_t>(v[1]); /* centi-Hz */
        const int64_t km = v[2] / 100;
        x.kmax = static_cast<uint8_t>(km < 1 ? 1 : (km > 255 ? 255 : km));
        ok = v[0] > 0 && v[1] >= 0 && v[2] % 100 == 0;
    } else {
        ok = false;
    }
    if (!ok) {
        if (f.bad < 255) ++f.bad;
        return;
    }
    if (f.n >= kLines) {
        if (f.lost < 255) ++f.lost;
        return;
    }
    f.l[f.n++] = x;
}

/* The input rate of a park of width bw_hz: 1 MHz / R, R as the M4's Park::begin picks it. */
inline uint32_t park_fs(uint32_t bw_hz) {
    const uint32_t bw = bw_hz ? bw_hz : 12500;
    uint32_t r = 32;
    while (r > 2 && 1000000u / r < 4u * bw) r >>= 1;
    return 1000000u / r;
}

/* The park's descriptor: the entries for its input rate, absolute lines
 * (and the LO, lo_off_hz from the park frequency) inside +-fs/2 of it.
 * Returns false when an entry did not fit (the ones that fit are kept). */
inline bool for_park(const File& f, uint64_t park_hz, uint32_t fs, int32_t lo_off_hz, fv::ArtefactSpec& a) {
    a = fv::ArtefactSpec{};
    bool ok = true;
    const int64_t span = fs / 2;
    for (int i = 0; i < f.n; ++i) {
        const Line& x = f.l[i];
        if (x.fs && x.fs != fs) continue;
        switch (x.kind) {
            case K_DC:
                if (lo_off_hz == 0) {
                    fv::art_set_dc(a, x.half);
                } else if (lo_off_hz <= span && lo_off_hz >= -span) {
                    ok &= fv::art_add_rf(a, lo_off_hz, x.half ? x.half : 1u);
                }
                break;
            case K_RF:
                ok &= fv::art_add_rf(a, static_cast<int32_t>(x.hz), x.half);
                break;
            case K_RFABS: {
                const int64_t off = x.hz - static_cast<int64_t>(park_hz);
                if (off <= span && off >= -span) ok &= fv::art_add_rf(a, static_cast<int32_t>(off), x.half);
                break;
            }
            case K_CLOCK: {
                /* fv::art_add_clock, with the full check that every harmonic in the band was kept */
                const uint64_t c = static_cast<uint64_t>(x.hz);
                const uint64_t lo = park_hz > static_cast<uint64_t>(span) ? park_hz - static_cast<uint64_t>(span) : 0;
                for (uint64_t k = (lo + c - 1) / c; k * c <= park_hz + static_cast<uint64_t>(span); ++k)
                    if (k >= 1) ok &= fv::art_add_rf(a, static_cast<int32_t>(static_cast<int64_t>(k * c) - static_cast<int64_t>(park_hz)), x.half);
                break;
            }
            case K_MOD:
                ok &= fv::art_add_mod(a, static_cast<uint32_t>(x.hz), x.half, x.kmax);
                break;
            default:
                break;
        }
    }
    return ok;
}

}  // namespace art
}  // namespace sigdet

#endif /*__SIGDET_ART_TEXT_HPP__*/
