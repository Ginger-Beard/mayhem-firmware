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

#ifndef __SIGDET_LISTEN_H__
#define __SIGDET_LISTEN_H__

/* Listen: how Signature Detect and RFI Hunt hand a frequency to the stock
 * Audio app (AnalogAudioView): which of its modes and receive filters, the
 * dial frequency and the tuning step. No demodulator of their own: only what
 * the Audio app offers on this firmware (freqman_db.cpp freqman_bandwidths):
 *   AM   DSB 9k (0), DSB 6k (1), USB+3k (2), LSB-3k (3), CW (4)
 *   NFM  8k5 (0), 11k (1), 12k5 (2), 16k (3)
 *   WFM  200k (0), 180k (1), 80k (2)
 * (option values as the Audio app's options row takes them). The CW option
 * is USB through a 600-800 Hz filter (dsp_fir_taps.hpp taps_0k7_usb_channel):
 * a carrier is heard as a ~700 Hz tone with the dial 700 Hz below it, so CW
 * tunes the dial there. USB / LSB tune the dial to the frequency itself (the
 * suppressed carrier, as SSB frequencies are quoted).
 *
 * Header only, no ChibiOS (host tested: rf_test dd_listen_test). Text forms:
 * the class-file key (listen=, sdcard/SIGDET/README.TXT) and the FREQMAN
 * fields m= / bw= (the band plan file, sigdet_hfband.hpp). */

#include <cstddef>
#include <cstdint>

namespace sigdet {

enum class Listen : uint8_t {
    Auto = 0, /* not set: the caller's default */
    Am9,
    Am6,
    Usb,
    Lsb,
    Cw,
    Nfm8,
    Nfm11,
    Nfm12,
    Nfm16,
    Wfm200,
    Wfm180,
    Wfm80,
    Count
};

/* The Audio app's modulation (ReceiverModel::Mode AMAudio / NarrowbandFMAudio
 * / WidebandFMAudio have these values). */
enum ListenMod : uint8_t {
    LISTEN_AM = 0,
    LISTEN_NFM = 1,
    LISTEN_WFM = 2,
};

struct ListenPlan {
    uint8_t mod;            /* ListenMod */
    uint8_t option;         /* the mode's filter option (table above) */
    int16_t dial_offset_hz; /* dial = signal frequency + this */
    uint32_t step_hz;       /* the Audio app's tuning step */
};

namespace listen_detail {

struct Entry {
    const char* key;    /* class-file form */
    const char* shown;  /* short form for the screen (3 characters at most) */
    const char* m;      /* FREQMAN m= */
    const char* bw;     /* FREQMAN bw= */
    ListenPlan plan;
};

/* Index = Listen value: one row per value, in order (checked below). */
inline constexpr Entry kTable[static_cast<size_t>(Listen::Count)] = {
    {"", "", "", "", {LISTEN_AM, 0, 0, 1000}},
    {"am", "AM", "AM", "DSB 9k", {LISTEN_AM, 0, 0, 1000}},
    {"am/6k", "AM", "AM", "DSB 6k", {LISTEN_AM, 1, 0, 1000}},
    {"usb", "USB", "AM", "USB+3k", {LISTEN_AM, 2, 0, 100}},
    {"lsb", "LSB", "AM", "LSB-3k", {LISTEN_AM, 3, 0, 100}},
    {"cw", "CW", "AM", "CW", {LISTEN_AM, 4, -700, 100}},
    {"nfm/8k5", "NFM", "NFM", "8k5", {LISTEN_NFM, 0, 0, 1000}},
    {"nfm/11k", "NFM", "NFM", "11k", {LISTEN_NFM, 1, 0, 1000}},
    {"nfm/12k5", "NFM", "NFM", "12k5", {LISTEN_NFM, 2, 0, 1000}},
    {"nfm", "NFM", "NFM", "16k", {LISTEN_NFM, 3, 0, 1000}},
    {"wfm", "WFM", "WFM", "200k", {LISTEN_WFM, 0, 0, 100000}},
    {"wfm/180k", "WFM", "WFM", "180k", {LISTEN_WFM, 1, 0, 100000}},
    {"wfm/80k", "WFM", "WFM", "80k", {LISTEN_WFM, 2, 0, 100000}},
};

inline const Entry* table() {
    return kTable;
}

/* A row left out or moved still compiles (the array is sized by Count, a
 * missing row zero-filled): every row has its strings and a step, the key
 * starts with its mode, and the rows that are looked up by value are where
 * their value says. */
constexpr bool starts(const char* s, const char* p) {
    for (; *p; s++, p++)
        if (*s != *p) return false;
    return true;
}
constexpr bool table_ok() {
    for (size_t i = 0; i < static_cast<size_t>(Listen::Count); i++) {
        const Entry& t = kTable[i];
        if (!t.key || !t.shown || !t.m || !t.bw || !t.plan.step_hz) return false;
        if (i > 0 && !starts(t.key, t.plan.mod == LISTEN_AM ? (t.plan.option >= 2 ? "" : "am") : (t.plan.mod == LISTEN_NFM ? "nfm" : "wfm"))) return false;
    }
    return kTable[0].key[0] == 0 && starts(kTable[static_cast<size_t>(Listen::Am9)].key, "am") && kTable[static_cast<size_t>(Listen::Am9)].plan.option == 0 &&
           starts(kTable[static_cast<size_t>(Listen::Cw)].key, "cw") && starts(kTable[static_cast<size_t>(Listen::Nfm16)].bw, "16k") &&
           starts(kTable[static_cast<size_t>(Listen::Wfm200)].bw, "200k");
}
static_assert(table_ok(), "sigdet_listen.hpp: the table rows must be in Listen order, each complete");

inline char lower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

/* [b, e) equals s, letters in any case. */
inline bool same(const char* b, const char* e, const char* s) {
    for (; b < e; b++, s++)
        if (!*s || lower(*b) != lower(*s)) return false;
    return *s == 0;
}

/* [b, e) equals s exactly (the FREQMAN names and keys). */
inline bool exact(const char* b, const char* e, const char* s) {
    for (; b < e; b++, s++)
        if (!*s || *b != *s) return false;
    return *s == 0;
}

}  // namespace listen_detail

inline const ListenPlan& listen_plan(Listen l) {
    const size_t i = static_cast<size_t>(l) < static_cast<size_t>(Listen::Count) ? static_cast<size_t>(l) : 0;
    return listen_detail::table()[i == 0 ? static_cast<size_t>(Listen::Am9) : i].plan; /* Auto: AM DSB 9k */
}

/* The class-file form ("nfm/12k5"; "" for Auto). */
inline const char* listen_key(Listen l) {
    return static_cast<size_t>(l) < static_cast<size_t>(Listen::Count) ? listen_detail::table()[static_cast<size_t>(l)].key : "";
}

/* Short form for the screen: AM NFM WFM USB LSB CW ("" for Auto). */
inline const char* listen_shown(Listen l) {
    return static_cast<size_t>(l) < static_cast<size_t>(Listen::Count) ? listen_detail::table()[static_cast<size_t>(l)].shown : "";
}

/* listen= value: am | am/9k | am/6k | usb | lsb | cw | nfm | nfm/8k5 |
 * nfm/11k | nfm/12k5 | nfm/16k | wfm | wfm/200k | wfm/180k | wfm/80k (any
 * case). Without a width: am 9k, nfm 16k, wfm 200k. False: not one of them. */
inline bool parse_listen(const char* b, const char* e, Listen& out) {
    using listen_detail::same;
    if (same(b, e, "am/9k")) {
        out = Listen::Am9;
        return true;
    }
    if (same(b, e, "nfm/16k")) {
        out = Listen::Nfm16;
        return true;
    }
    if (same(b, e, "wfm/200k")) {
        out = Listen::Wfm200;
        return true;
    }
    for (size_t i = 1; i < static_cast<size_t>(Listen::Count); i++) {
        if (same(b, e, listen_detail::table()[i].key)) {
            out = static_cast<Listen>(i);
            return true;
        }
    }
    return false;
}

/* FREQMAN m= and bw= (the Audio app's names: m=AM bw=LSB-3k, m=NFM bw=16k;
 * exact case, as the stock FREQMAN parser). No bw: the mode's default (AM
 * DSB 9k, NFM 16k, WFM 200k). No m (mb == me): Auto, and bw must be absent
 * too. False: a name the Audio app does not have (or SPEC / AMFM / FMAM). */
inline bool listen_from_freqman(const char* mb, const char* me, const char* bb, const char* be, Listen& out) {
    using listen_detail::exact;
    if (mb == me) {
        out = Listen::Auto;
        return bb == be;
    }
    static constexpr const char* kMods[3] = {"AM", "NFM", "WFM"};
    static constexpr Listen kDefault[3] = {Listen::Am9, Listen::Nfm16, Listen::Wfm200};
    for (uint8_t m = 0; m < 3; m++) {
        if (!exact(mb, me, kMods[m])) continue;
        if (bb == be) {
            out = kDefault[m];
            return true;
        }
        for (size_t i = 1; i < static_cast<size_t>(Listen::Count); i++) {
            const auto& t = listen_detail::table()[i];
            if (t.plan.mod == m && exact(bb, be, t.bw)) {
                out = static_cast<Listen>(i);
                return true;
            }
        }
        return false;
    }
    return false;
}

/* What Listen opens: the rule's mode, else the band segment's (HF band
 * plan), else AM DSB 9k (hears any signal's envelope: pulses, buzz, AM). */
inline Listen listen_pick(Listen rule, Listen segment) {
    if (rule != Listen::Auto) return rule;
    if (segment != Listen::Auto) return segment;
    return Listen::Am9;
}

/* A rule's mode belongs to its frequency: kept while the Fox Hunt target is
 * moved by up to this much (centring a channel), dropped further away. */
constexpr uint32_t kListenKeepKhz = 100;

inline bool listen_still_applies(uint32_t f_khz, uint32_t rule_khz) {
    const uint32_t d = f_khz > rule_khz ? f_khz - rule_khz : rule_khz - f_khz;
    return d <= kListenKeepKhz;
}

/* The dial frequency for a signal at f_hz (never below 0). 64 bits: the
 * HackRF tunes to 7.25 GHz, past a uint32 of Hz (4.29 GHz). */
inline uint64_t listen_dial_hz(uint64_t f_hz, Listen l) {
    const int32_t off = listen_plan(l).dial_offset_hz;
    if (off < 0 && f_hz < static_cast<uint64_t>(-off)) return 0;
    return static_cast<uint64_t>(static_cast<int64_t>(f_hz) + off);
}

} /* namespace sigdet */

#endif /*__SIGDET_LISTEN_H__*/
