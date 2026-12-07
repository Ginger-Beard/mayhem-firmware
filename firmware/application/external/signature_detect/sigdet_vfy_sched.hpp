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

/* Verification parks of Signature Detect's NB rules with verify= (the app's
 * side; the check itself is PSDM's, baseband/sigdet_verify.hpp): which rows
 * to park on, when, and how a row shows the outcome. Integer only, no UI or
 * ChibiOS dependency (host tested: rf_test dd_vfy_test).
 *
 * A row of a rule with verify= (one frequency, or one raster channel) gets an
 * entry when it is listed. It is due for a park at once; the app parks on the
 * due row heard most recently (within kVfyHitS: a transmission that outlasts
 * the image switch is caught), one park at a time, at most one every
 * kVfyGapMs and no more than about 10 % of the time (vfy_budget_ok). The
 * outcome:
 *   - modulated (V_MOD): verified, the row loses its '?'; holds kVfyHoldS;
 *   - a line, a gated / mains-modulated line, several lines, clicks: failed,
 *     per the rule's vfail=: mark (the row shows '~'), drop (the row goes,
 *     a grey row, and is not listed again while the verdict holds), keep
 *     (logged only, '?' as before); holds kVfyHoldS;
 *   - nothing on during the park (V_NOSIG): '?' stays, again at the next hit
 *     after 30 s, then 2 min; after kVfyMaxNosig (3) such parks no more
 *     ("not on during 3 checks");
 *   - a park cut short (gains changed, Fox Hunt, map): again in 30 s.
 * A verdict past its hold is checked again at the next hit, and a row whose
 * park frequency (a wide rule's strongest point) moved by more than half the
 * width starts again. */

#ifndef __SIGDET_VFY_SCHED_HPP__
#define __SIGDET_VFY_SCHED_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_vfy.hpp"

namespace ui::external_app::signature_detect {

constexpr uint32_t kVfyHoldS = 600;                          /* a verdict holds 10 min */
constexpr uint32_t kVfyHitS = 10;                            /* parked on only while heard within this */
constexpr uint8_t kVfyMaxNosig = 3;                          /* parks with nothing on before it stays '?' */
constexpr uint32_t kVfyRetryS[kVfyMaxNosig - 1] = {30, 120}; /* after the first and the second */
constexpr uint32_t kVfyAbortRetryS = 30;                     /* a park cut short */
constexpr uint32_t kVfyGapMs = 5000;                         /* at most one park every 5 s ... */
constexpr uint32_t kVfyShare = 10;                           /* ... and about this % of the time */
constexpr uint16_t kVfyParkMs = 300;                         /* the park's length (PSDM MODE_VERIFY) */
constexpr uint32_t kVfyTimeoutMs = kVfyParkMs + 1000;        /* the image switch each way and the park; no result by then: cut short */
constexpr uint16_t kVfyPeakKhz = 25;                         /* a rule wider than this is parked at its strongest point */
constexpr uint8_t kVfyOneFreq = 0xFF;                        /* VfyEntry::chan of a one-frequency rule */

enum VfyState : uint8_t {
    VS_NEW = 0, /* not checked yet */
    VS_PASS,    /* modulated */
    VS_FAIL,    /* a line etc. (VfyEntry::verdict) */
    VS_NOSIG,   /* not on during its last park(s) */
};

/* How a row shows it. */
enum VfyShow : uint8_t {
    VSH_UNCHECKED = 0, /* '?' (low confidence: energy only) */
    VSH_PASS,          /* no mark: checked, modulated */
    VSH_FAIL,          /* '~': checked, not what the rule claims */
    VSH_HIDE,          /* dropped: not listed while the verdict holds */
};

struct VfyEntry {
    uint32_t f_khz;  /* where it is parked */
    uint32_t hit_s;  /* its last listing hit (now_s) */
    uint32_t park_s; /* its last park, 0: none */
    uint32_t next_s; /* not parked on before this */
    uint8_t used;
    uint8_t rule, chan; /* NB rule, raster channel (kVfyOneFreq) */
    uint8_t state;      /* VfyState */
    uint8_t verdict;    /* sigdet::vfy::Verdict of the last park */
    uint8_t nosig;      /* parks in a row with nothing on */
    uint8_t vfail;      /* the rule's VfyFail */
    uint8_t parks;
    /* the evidence of the last park with a signal (the Detection view, the log) */
    int16_t snr_cdb, c1_milli, amcorr_milli;
    uint16_t period_ms10, burst_ms10;
    uint8_t mains_n, flags;
};
static_assert(sizeof(VfyEntry) == 36, "VfyEntry: 36 bytes");

struct VfyTable {
    static constexpr size_t kN = 12; /* Tracker::kMaxEntities */
    VfyEntry e[kN];
    uint32_t parks, passes, fails, nosigs, cut;
    uint32_t park_ms; /* time parked (switches included) */

    void clear() { *this = VfyTable{}; }

    VfyEntry* find(uint8_t rule, uint8_t chan) {
        for (auto& x : e)
            if (x.used && x.rule == rule && x.chan == chan) return &x;
        return nullptr;
    }

    /* A listing hit of a row: its entry (made, or another's slot taken: the
     * stalest hit, a dropped row still held back only when nothing else is
     * left). A park frequency moved by more than half the width starts
     * again. */
    VfyEntry& hit(uint8_t rule, uint8_t chan, uint32_t f_khz, uint16_t bw_khz, uint8_t vfail, uint32_t now) {
        VfyEntry* x = find(rule, chan);
        if (!x) {
            for (auto& y : e)
                if (!y.used) {
                    x = &y;
                    break;
                }
        }
        if (!x) {
            for (int pass = 0; pass < 2 && !x; pass++)
                for (auto& y : e) {
                    if (pass == 0 && show(y, now) == VSH_HIDE) continue;
                    if (!x || y.hit_s < x->hit_s) x = &y;
                }
        }
        if (!x->used || x->rule != rule || x->chan != chan) {
            *x = VfyEntry{};
            x->used = 1;
            x->rule = rule;
            x->chan = chan;
            x->f_khz = f_khz;
        }
        const uint32_t d = f_khz > x->f_khz ? f_khz - x->f_khz : x->f_khz - f_khz;
        if (2 * d > bw_khz) {
            x->state = VS_NEW;
            x->nosig = 0;
            x->next_s = 0;
            x->f_khz = f_khz;
        }
        x->vfail = vfail;
        x->hit_s = now;
        return *x;
    }

    static VfyShow show(const VfyEntry& x, uint32_t now) {
        if (x.state == VS_PASS) return VSH_PASS;
        if (x.state != VS_FAIL) return VSH_UNCHECKED;
        switch (x.vfail) {
            case 0: /* VFAIL_MARK */
                return VSH_FAIL;
            case 1: /* VFAIL_DROP */
                return now < x.next_s ? VSH_HIDE : VSH_UNCHECKED;
            default:
                return VSH_UNCHECKED;
        }
    }

    static bool due(const VfyEntry& x, uint32_t now) {
        if (!x.used || (x.state == VS_NOSIG && x.nosig >= kVfyMaxNosig)) return false;
        return now >= x.next_s;
    }

    /* The row to park on now: due, heard within kVfyHitS, the most recent. */
    VfyEntry* pick(uint32_t now) {
        VfyEntry* best = nullptr;
        for (auto& x : e) {
            if (!due(x, now) || now - x.hit_s > kVfyHitS) continue;
            if (!best || x.hit_s > best->hit_s) best = &x;
        }
        return best;
    }

    /* A park's outcome (park_ms: its time, switches included). */
    void result(VfyEntry& x, const sigdet::vfy::Report& r, uint32_t now, uint32_t ms) {
        parks++;
        park_ms += ms;
        x.parks = static_cast<uint8_t>(x.parks < 255 ? x.parks + 1 : 255);
        x.park_s = now;
        x.verdict = r.verdict;
        if (r.verdict == sigdet::vfy::V_NOSIG) {
            nosigs++;
            if (x.state == VS_PASS || x.state == VS_FAIL) {
                x.next_s = now + kVfyRetryS[0]; /* a verdict past its hold stands until a park sees the signal */
                return;
            }
            x.state = VS_NOSIG;
            if (x.nosig < kVfyMaxNosig) x.nosig++;
            x.next_s = x.nosig < kVfyMaxNosig ? now + kVfyRetryS[x.nosig - 1] : 0xFFFFFFFFu;
            return;
        }
        x.nosig = 0;
        x.state = r.verdict == sigdet::vfy::V_MOD ? VS_PASS : VS_FAIL;
        if (x.state == VS_PASS)
            passes++;
        else
            fails++;
        x.next_s = now + kVfyHoldS;
        x.snr_cdb = r.snr_band_cdb;
        x.c1_milli = r.c1_milli;
        x.amcorr_milli = r.amcorr_milli;
        x.period_ms10 = r.period_ms10;
        x.burst_ms10 = r.burst_ms10;
        x.mains_n = r.mains_n;
        x.flags = r.flags;
    }

    /* A park cut short: no outcome; again in kVfyAbortRetryS. */
    void cut_short(VfyEntry& x, uint32_t now, uint32_t ms) {
        cut++;
        park_ms += ms;
        x.next_s = now + kVfyAbortRetryS;
    }
};

/* Room for a park now: at most one every kVfyGapMs, and the time since the
 * last one at least (100 / kVfyShare - 1) x its length (~10 % in all). */
inline bool vfy_budget_ok(uint32_t now_ms, uint32_t last_end_ms, uint32_t last_len_ms, bool any) {
    if (!any) return true;
    uint32_t need = last_len_ms * (100 / kVfyShare - 1);
    if (need < kVfyGapMs) need = kVfyGapMs;
    return now_ms - last_end_ms >= need;
}

/* The mark after a row's label. */
inline char vfy_mark(VfyShow s) {
    return s == VSH_PASS ? 0 : (s == VSH_FAIL ? '~' : '?');
}

inline const char* vfy_verdict_name(uint8_t v) {
    static constexpr const char* kNames[] = {"nosig", "mod", "carrier", "pulsed", "mains", "lines", "impulse"};
    return v < sizeof(kNames) / sizeof(kNames[0]) ? kNames[v] : "?";
}

inline const char* vfy_state_name(uint8_t s) {
    static constexpr const char* kNames[] = {"new", "pass", "fail", "nosig"};
    return s < sizeof(kNames) / sizeof(kNames[0]) ? kNames[s] : "?";
}

}  // namespace ui::external_app::signature_detect

#endif /*__SIGDET_VFY_SCHED_HPP__*/
