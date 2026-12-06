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

/* Class hints of the RFI Hunt app (/RFIHUNT/HINTS.TXT, sdcard/RFIHUNT/
 * README.TXT): device types, each with what it looks like and the step that
 * confirms it. A hint is never a verdict: the screen shows the best matches
 * and their confirm step. Parsing and matching only, no files (host tested).
 *
 * One class per line: HINT,key=value,... ('#' starts a comment; lines up to
 * 200 characters). Keys:
 *   label=    up to 23 characters
 *   mains=    50 | 60 | any: the region the line is for (the other region's
 *             lines are skipped)
 *   hum=      none | gate | line | any: the envelope's mains pattern (gate:
 *             bursts at twice the mains frequency, even harmonics; line: at
 *             the mains frequency; any: either)
 *   peaks=    lo-hi bursts per mains cycle in the fold
 *   period=   lo-hi ms between bursts (track meter)
 *   width=    lo-hi ms of one burst
 *   duty=     lo-hi % on
 *   band=     lo-hi MHz where it is usually found
 *   comb=     lo-hi kHz spacing of its spectral lines (the Comb measurement)
 *   cdrift=   stable | drifts: whether the comb's lines move over a Comb run
 *             (a crystal clock stays put, a switching supply moves with load)
 *   legit=1   probably a legitimate service, not a fault
 *   confirm=  the confirmation step, up to 63 characters, last on the line
 *             (may contain commas)
 * Ranges are "lo-hi" or one value. */

#ifndef __RFI_HINTS_HPP__
#define __RFI_HINTS_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_hum.hpp"
#include "sigdet_pulse.hpp"

namespace ui::external_app::rfi_hunt {

enum HumKind : uint8_t {
    HUM_UNSET = 0,
    HUM_NONE,
    HUM_GATE,
    HUM_LINE,
    HUM_ANY,
};

struct HintClass {
    char label[24];
    char confirm[64];
    uint8_t mains; /* 0 any, 50, 60 */
    uint8_t hum;   /* HumKind */
    uint8_t peaks_lo, peaks_hi;
    uint16_t period_lo, period_hi; /* 0.1 ms; 0/0 unset */
    uint16_t width_lo, width_hi;   /* 0.1 ms */
    uint8_t duty_lo, duty_hi;      /* % (0/0 unset) */
    uint32_t band_lo, band_hi;     /* kHz */
    uint16_t comb_lo, comb_hi;     /* kHz */
    uint8_t cdrift;                /* 0 unset, 1 stable, 2 drifts */
    uint8_t legit;
    bool has_peaks;
};

/* What the Characterise screen has measured so far. */
struct Observed {
    bool hum_known;
    uint8_t hum; /* HumKind: NONE, GATE or LINE */
    bool fold_known;
    uint8_t peaks; /* fold peaks per mains cycle */
    bool pulse_known;
    uint32_t period_us, width_us;
    uint32_t f_khz;
    bool comb_known;    /* a Comb run finished */
    uint32_t comb_hz;   /* its spacing, 0: no comb found */
    uint8_t comb_conf;  /* its confidence 0..100 (rfi_comb.hpp) */
    bool comb_drift_known;
    bool comb_drifting;
};

/* The meter's pulse timing as evidence: known only while the pulse gate holds
 * a regular, current train (common/sigdet_pulse.hpp), so a stale or random
 * period can neither earn a period= class its points nor rule one out. */
inline void observe_pulse(Observed& o, const sigdet::PulseGate& g) {
    o.pulse_known = g.valid();
    o.period_us = g.period_us();
    o.width_us = g.width_us();
}

/* A comb found with less confidence than this (the Characterise screen paints
 * it white, under the yellow threshold) is no evidence for a comb= class. */
constexpr uint8_t kHintCombConf = 30;

namespace hints_detail {
inline const char* field_end(const char* p) {
    while (*p && *p != ',') p++;
    return p;
}
/* Unsigned decimal with up to `dec` decimals, scaled by 10^dec. */
inline bool parse_num(const char*& p, const char* end, uint32_t& v, int dec) {
    uint32_t x = 0;
    int d = -1;
    bool any = false;
    while (p < end && ((*p >= '0' && *p <= '9') || *p == '.')) {
        if (*p == '.') {
            if (d >= 0) return false;
            d = 0;
        } else {
            if (d >= 0) {
                if (d >= dec) {
                    p++;
                    continue;
                }
                d++;
            }
            if (x > 400000000u) return false;
            x = x * 10 + static_cast<uint32_t>(*p - '0');
            any = true;
        }
        p++;
    }
    if (!any) return false;
    for (int k = d < 0 ? 0 : d; k < dec; k++) {
        if (x > 0xFFFFFFFFu / 10u) return false; /* the scaling must not wrap either */
        x *= 10;
    }
    v = x;
    return true;
}
inline bool parse_range(const char* p, const char* end, uint32_t& lo, uint32_t& hi, int dec) {
    if (!parse_num(p, end, lo, dec)) return false;
    hi = lo;
    if (p < end && *p == '-') {
        p++;
        if (!parse_num(p, end, hi, dec)) return false;
    }
    return p == end && hi >= lo;
}
inline bool key_is(const char* p, const char* key, const char*& val) {
    const size_t n = strlen(key);
    if (strncmp(p, key, n) != 0 || p[n] != '=') return false;
    val = p + n + 1;
    return true;
}
inline void copy_text(char* dst, size_t cap, const char* a, const char* b) {
    size_t n = static_cast<size_t>(b - a);
    while (n && (a[n - 1] == '\r' || a[n - 1] == '\n' || a[n - 1] == ' ')) n--;
    if (n >= cap) n = cap - 1;
    memcpy(dst, a, n);
    dst[n] = 0;
}
}  // namespace hints_detail

enum class HintParse : uint8_t {
    Ok,
    Skip, /* comment, blank, another type, or the other region */
    Bad,
};

/* region: 50 or 60 (mains frequency of the user's region). */
inline HintParse parse_hint(const char* line, uint8_t region, HintClass& h) {
    using namespace hints_detail;
    while (*line == ' ' || *line == '\t') line++;
    if (!*line || *line == '#' || *line == '\r' || *line == '\n') return HintParse::Skip;
    if (strncmp(line, "HINT,", 5) != 0) return HintParse::Skip;
    memset(&h, 0, sizeof(h));
    const char* p = line + 5;
    bool have_label = false;
    while (*p) {
        const char* val;
        const char* end = field_end(p);
        uint32_t lo, hi;
        if (key_is(p, "confirm", val)) {
            copy_text(h.confirm, sizeof(h.confirm), val, val + strlen(val));
            break;
        } else if (key_is(p, "label", val)) {
            copy_text(h.label, sizeof(h.label), val, end);
            have_label = h.label[0] != 0;
        } else if (key_is(p, "mains", val)) {
            if (end - val == 3 && !strncmp(val, "any", 3)) /* exactly: not "anything" */
                h.mains = 0;
            else if (parse_range(val, end, lo, hi, 0) && (lo == 50 || lo == 60) && hi == lo)
                h.mains = static_cast<uint8_t>(lo);
            else
                return HintParse::Bad;
        } else if (key_is(p, "hum", val)) {
            const size_t n = static_cast<size_t>(end - val);
            if (n == 4 && !strncmp(val, "none", 4))
                h.hum = HUM_NONE;
            else if (n == 4 && !strncmp(val, "gate", 4))
                h.hum = HUM_GATE;
            else if (n == 4 && !strncmp(val, "line", 4))
                h.hum = HUM_LINE;
            else if (n == 3 && !strncmp(val, "any", 3))
                h.hum = HUM_ANY;
            else
                return HintParse::Bad;
        } else if (key_is(p, "peaks", val)) {
            if (!parse_range(val, end, lo, hi, 0) || hi > 32) return HintParse::Bad;
            h.peaks_lo = static_cast<uint8_t>(lo);
            h.peaks_hi = static_cast<uint8_t>(hi);
            h.has_peaks = true;
        } else if (key_is(p, "period", val) || key_is(p, "width", val)) {
            const bool per = p[0] == 'p';
            if (!parse_range(val, end, lo, hi, 1) || hi > 65535) return HintParse::Bad;
            (per ? h.period_lo : h.width_lo) = static_cast<uint16_t>(lo);
            (per ? h.period_hi : h.width_hi) = static_cast<uint16_t>(hi ? hi : 1);
        } else if (key_is(p, "duty", val)) {
            if (!parse_range(val, end, lo, hi, 0) || hi > 100) return HintParse::Bad;
            h.duty_lo = static_cast<uint8_t>(lo);
            h.duty_hi = static_cast<uint8_t>(hi ? hi : 1);
        } else if (key_is(p, "band", val)) {
            if (!parse_range(val, end, lo, hi, 3)) return HintParse::Bad;
            h.band_lo = lo;
            h.band_hi = hi;
        } else if (key_is(p, "comb", val)) {
            if (!parse_range(val, end, lo, hi, 0) || hi > 65535) return HintParse::Bad;
            h.comb_lo = static_cast<uint16_t>(lo);
            h.comb_hi = static_cast<uint16_t>(hi ? hi : 1);
        } else if (key_is(p, "cdrift", val)) {
            const size_t n = static_cast<size_t>(end - val);
            if (n == 6 && !strncmp(val, "stable", 6))
                h.cdrift = 1;
            else if (n == 6 && !strncmp(val, "drifts", 6))
                h.cdrift = 2;
            else
                return HintParse::Bad;
        } else if (key_is(p, "legit", val)) {
            h.legit = *val == '1';
        } else if (key_is(p, "valid", val)) {
            /* how the line was validated (doc / standin / real): informative */
        } else {
            return HintParse::Bad;
        }
        p = *end ? end + 1 : end;
    }
    if (!have_label) return HintParse::Bad;
    if (h.mains && h.mains != region) return HintParse::Skip;
    return HintParse::Ok;
}

/* Gate (bursts at twice the mains, even harmonics) or line (the fundamental's
 * odd harmonics as strong) from a hum window of the region's family: the
 * mean of harmonics 2, 4, 8 against 3, 7, 9 (5, 6, 10, 12 are shared with
 * the other family or left out). */
inline uint8_t hum_kind(const sigdet::HumLevels& l, uint8_t region) {
    const sigdet::HumVerdict v = sigdet::hum_verdict(l);
    if (!v.family) return HUM_NONE;
    const int8_t* h = v.family == 60 ? l.h60 : l.h50;
    (void)region;
    const int32_t even = (h[1] + h[3] + h[7]) / 3;
    const int32_t odd = (h[2] + h[6] + h[8]) / 3;
    return even - odd >= 6 ? HUM_GATE : HUM_LINE;
}

/* Score of a class against what was measured. Every feature a class names
 * is evidence it requires: band (the target inside it), hum, fold peaks,
 * burst period and comb spacing. One that was measured and does not match
 * puts the class out (-1000); one not measured yet holds it back (0), so a
 * class is offered (> 0) only on its own evidence: never out of its band,
 * never on another feature alone. Width and duty, measured with the period,
 * and the comb's drift (cdrift=), measured with the comb, add or take a
 * point. Matches score hum 3 (any 2), peaks 2, period 2, comb 2 (the spacing
 * rounded to whole kHz), band 1. A Comb run that found no comb puts every
 * comb= class out; one whose comb has under kHintCombConf confidence holds
 * them back (a weak comb is neither evidence for nor against). hum=none is
 * weak evidence (1 point: most signals have no mains hum) and never carries
 * a class alone (2026-12-04: "USB 3.0 device", hum=none, came first on any
 * 2.4 GHz target without hum, such as ordinary Wi-Fi traffic). With a
 * matching band= it does (1 + 1 > weak), on purpose: a class that names its
 * band and no hum is offered for an in-band target without hum. */
inline int32_t hint_score(const HintClass& h, const Observed& o) {
    int32_t s = 0, weak = 0;
    bool wait = false; /* a required feature not measured yet */
    auto in = [](uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; };
    /* one required feature: known? matches? */
    auto need = [&s, &wait](bool known, bool match, int32_t pts) {
        if (!known)
            wait = true;
        else if (match)
            s += pts;
        else
            s = -1000;
        return known && match;
    };
    const bool comb_usable = o.comb_known && (!o.comb_hz || o.comb_conf >= kHintCombConf);
    if (h.band_hi) need(o.f_khz != 0, in(o.f_khz, h.band_lo, h.band_hi), 1);
    if (s >= 0 && h.hum) {
        const bool none = h.hum == HUM_NONE;
        if (need(o.hum_known, h.hum == HUM_ANY ? o.hum != HUM_NONE : o.hum == h.hum, h.hum == HUM_ANY ? 2 : (none ? 1 : 3)) && none) weak = 1;
    }
    if (s >= 0 && h.has_peaks) need(o.fold_known, in(o.peaks, h.peaks_lo, h.peaks_hi), 2);
    if (s >= 0 && h.period_hi) need(o.pulse_known, in(o.period_us / 100, h.period_lo, h.period_hi), 2);
    if (s >= 0 && h.comb_hi) need(comb_usable, o.comb_hz && in((o.comb_hz + 500) / 1000, h.comb_lo, h.comb_hi), 2);
    if (s < 0) return -1000;
    /* weak: hum=none matched (1 point). Only that: not offered. hum=none plus a band= match
     * (2 points) is offered on purpose (see above); so is anything with a strong feature. */
    if (wait || s <= weak) return 0;
    if (o.pulse_known) {
        if (h.width_hi) s += in(o.width_us / 100, h.width_lo, h.width_hi) ? 1 : -1;
        if (h.duty_hi && o.period_us) s += in(o.width_us * 100 / o.period_us, h.duty_lo, h.duty_hi) ? 1 : -1;
    }
    if (h.cdrift && comb_usable && o.comb_hz && o.comb_drift_known) s += ((h.cdrift == 2) == o.comb_drifting) ? 1 : -1;
    return s > 0 ? s : 1;
}

/* The features of class h that matched what was measured (the evidence
 * behind its score), '+' separated: band, hum, peaks, period, width, duty,
 * comb, cdrift; "-" when none. For the HINT log row. */
inline void hint_evidence(const HintClass& h, const Observed& o, char* out, size_t cap) {
    size_t n = 0;
    auto add = [&](bool yes, const char* w) {
        if (!yes) return;
        const size_t k = strlen(w);
        if (n + (n ? 1 : 0) + k + 1 > cap) return;
        if (n) out[n++] = '+';
        memcpy(out + n, w, k);
        n += k;
    };
    auto in = [](uint32_t v, uint32_t lo, uint32_t hi) { return v >= lo && v <= hi; };
    const bool comb_usable = o.comb_known && (!o.comb_hz || o.comb_conf >= kHintCombConf);
    if (cap) out[0] = 0;
    add(h.band_hi && o.f_khz && in(o.f_khz, h.band_lo, h.band_hi), "band");
    add(h.hum && o.hum_known && (h.hum == HUM_ANY ? o.hum != HUM_NONE : o.hum == h.hum), h.hum == HUM_NONE ? "no_hum" : "hum");
    add(h.has_peaks && o.fold_known && in(o.peaks, h.peaks_lo, h.peaks_hi), "peaks");
    add(h.period_hi && o.pulse_known && in(o.period_us / 100, h.period_lo, h.period_hi), "period");
    add(h.width_hi && o.pulse_known && in(o.width_us / 100, h.width_lo, h.width_hi), "width");
    add(h.duty_hi && o.pulse_known && o.period_us && in(o.width_us * 100 / o.period_us, h.duty_lo, h.duty_hi), "duty");
    add(h.comb_hi && comb_usable && o.comb_hz && in((o.comb_hz + 500) / 1000, h.comb_lo, h.comb_hi), "comb");
    add(h.cdrift && comb_usable && o.comb_hz && o.comb_drift_known && (h.cdrift == 2) == o.comb_drifting, "cdrift");
    if (!n && cap > 1) {
        out[0] = '-';
        n = 1;
    }
    if (cap) out[n < cap ? n : cap - 1] = 0;
}

/* Ranking of two offered classes: the higher score; on a tie a comb= range
 * at most half as wide (an 85 kHz comb says more for a 79-90 kHz class than
 * for a 10-200 kHz one; two broad ranges such as 10-200 and 39-200 keep
 * their file order; a class without comb= counts as the widest), else the
 * earlier line. */
inline bool hint_better(int32_t v, const HintClass& h, int32_t v_other, const HintClass& other) {
    if (v != v_other) return v > v_other;
    const uint32_t w = h.comb_hi ? static_cast<uint32_t>(h.comb_hi - h.comb_lo) : 0x10000u;
    const uint32_t wo = other.comb_hi ? static_cast<uint32_t>(other.comb_hi - other.comb_lo) : 0x10000u;
    return w * 2 <= wo && w < wo;
}

/* Word wrap `text` into `nlines` rows of `cols` characters (row i at
 * rows + i * stride, NUL terminated; cols < stride, cols >= 3). Breaks at
 * spaces; a word longer than a row is cut. Returns the rows used; when the
 * text does not fit, the last row ends in ".." so the cut is visible. */
inline size_t wrap_words(const char* text, char* rows, size_t stride, size_t nlines, size_t cols) {
    size_t used = 0;
    const char* p = text;
    for (size_t i = 0; i < nlines; i++) rows[i * stride] = 0;
    while (*p == ' ') p++;
    while (*p && used < nlines) {
        char* out = rows + used * stride;
        const size_t n = strlen(p);
        size_t take = n;
        if (n > cols) {
            take = cols;
            while (take > 0 && p[take] != ' ') take--;
            if (take == 0) take = cols; /* one word longer than the row: cut it */
        }
        size_t k = take;
        while (k > 0 && p[k - 1] == ' ') k--;
        memcpy(out, p, k);
        out[k] = 0;
        used++;
        p += take;
        while (*p == ' ') p++;
        if (*p && used == nlines) {
            size_t m = k > cols - 2 ? cols - 2 : k;
            out[m] = '.';
            out[m + 1] = '.';
            out[m + 2] = 0;
        }
    }
    return used;
}

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_HINTS_HPP__*/
