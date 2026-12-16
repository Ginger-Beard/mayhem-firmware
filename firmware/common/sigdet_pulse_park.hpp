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

/* Pulse park of the Signature Detect app (PSDM MODE_PULSE): the raw 4 Msps
 * path for pulsed signals the measure park cannot resolve. One park of
 * park_ms at a frequency (the signal centred at 0 Hz), then one result of
 * counts; nothing that names a transmitter (no Mode S address, squawk,
 * position or call sign) leaves the analyser: frames are checked and dropped.
 *
 * Front end: |x|^2 of each int8 sample (0.25 us) into a ring; the noise floor
 * from block means of the quiet samples. A pulse is a run above 16x the floor
 * (12 dB); its width is measured at half amplitude (a quarter of its peak
 * power) around its peak, its time at that leading edge.
 *
 * What is counted:
 *  - Mode S replies (1090 MHz; ICAO Annex 10 vol IV): the preamble (0.5 us
 *    pulses at 0, 1.0, 3.5, 4.5 us, quiet between), 56 or 112 PPM bits (1 us,
 *    the pulse in the first or second half), the 24 bit parity
 *    (generator 0x1FFF409). DF17/18 (extended squitter, ADS-B) whose parity
 *    field matches and DF11 (all-call) whose parity differs only in the
 *    interrogator code (7 bits) are good; every other format overlays
 *    the address on the parity and cannot be checked without keeping one:
 *    counted as unchecked.
 *  - SSR interrogations (1030 MHz): two 0.8 us pulses (2..5 samples) 8.0 us
 *    (mode A) or 21.0 us (mode C) apart with nothing between them but a P2
 *    pulse 2.0 us after the first; a Mode S P6 (16.25 or 30.25 us) 3.5 us
 *    after a 0.8 us P1.
 *  - DME / TACAN pulse pairs: two 3.5 us pulses (2.75..4.5 us at half
 *    amplitude) 12 us (X) or 30 / 36 us (Y) apart.
 *  - Every pulse's width (histogram) and the repetition intervals of the
 *    pulse train (the three commonest, for radar PRI), measurement only.
 *
 * The keys are timing at 0.25 us resolution: pulse width and spacing within
 * a sample of the standard values, plus the parity for Mode S. A gated
 * carrier (tens of us) or noise spikes (single samples) do not make them.
 * Header only, no ChibiOS: the host test runs it as it is. */

#ifndef __SIGDET_PULSE_PARK_HPP__
#define __SIGDET_PULSE_PARK_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet::pulse {

constexpr uint32_t kSampleRate = 4000000; /* 4 samples a microsecond */
constexpr uint32_t kRing = 4096;          /* |x|^2 history, 1.024 ms */
constexpr uint32_t kRingMask = kRing - 1;
constexpr uint32_t kModeSLook = 32 + 4 * 112 + 4; /* preamble + longest frame + a little */
constexpr size_t kKeep = 512;                     /* pulse times kept for the PRI */
constexpr size_t kWidthBins = 16;                 /* 0.25 us bins 0..14, 15 = longer */
constexpr uint32_t kThreshold = 16;               /* x floor (12 dB: noise |x|^2 passes it e^-16 of the time) */

/* Mode S parity of the first n bits (MSB of bits[0] first): the 24 bit field
 * the sender puts after them (ICAO Annex 10 vol IV, generator 0x1FFF409). */
inline uint32_t modes_parity(const uint8_t* bits, uint32_t n) {
    uint32_t r = 0;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t b = (bits[i >> 3] >> (7 - (i & 7))) & 1u;
        const uint32_t top = ((r >> 23) & 1u) ^ b;
        r = (r << 1) & 0xFFFFFFu;
        if (top) r ^= 0xFFF409u;
    }
    return r;
}

/* The received parity field XOR the parity of the rest: 0 for a good DF17,
 * the interrogator code for a good DF11, the address for the other formats. */
inline uint32_t modes_syndrome(const uint8_t* bits, uint32_t n) {
    const uint32_t k = n / 8;
    const uint32_t field = (static_cast<uint32_t>(bits[k - 3]) << 16) | (static_cast<uint32_t>(bits[k - 2]) << 8) | bits[k - 1];
    return modes_parity(bits, n - 24) ^ field;
}

struct Result {
    uint32_t samples{0};
    uint32_t floor{0};   /* mean |x|^2 of the quiet samples (int8 units) */
    uint32_t peak{0};    /* largest |x|^2 */
    uint32_t clip{0};    /* samples at the int8 rails */
    uint32_t pulses{0};  /* pulses found */
    uint32_t kept{0};    /* pulse times kept (kKeep at most) */
    uint32_t pre{0};     /* Mode S preamble shapes */
    uint32_t es_ok{0};   /* DF17 / DF18, parity good */
    uint32_t acq_ok{0};  /* DF11, parity good within the interrogator code */
    uint32_t unchk{0};   /* other DFs (address overlaid on the parity) */
    uint32_t ms_bad{0};  /* DF17/18/11 with a bad parity */
    uint32_t pend_full{0}; /* preamble candidates or frames dropped: lists full */
    uint32_t ssr_a{0};   /* P1-P3 8.0 us, nothing between but P2 */
    uint32_t ssr_c{0};   /* P1-P3 21.0 us */
    uint32_t ssr_p2{0};  /* ... of them with the P2 pulse */
    uint32_t ssr_s{0};   /* Mode S interrogation: P1, P2, P6 */
    uint32_t dme_x{0};   /* 3.5 us pairs 12 us apart */
    uint32_t dme_y{0};   /* ... 30 or 36 us apart */
    uint16_t width[kWidthBins]{};
    uint32_t pri_us[3]{}; /* commonest repetition intervals (us, 0 none) */
    uint16_t pri_n[3]{};
};

/* What a park's counts name at its frequency (two keys each: the timing of
 * the pulses and, for Mode S, the parity; the frequency is the service's).
 * One parity-good extended squitter is decisive (a chance pass is 2^-24 a
 * preamble); DF11 has 7 bits of slack, so two. */
enum Name : uint8_t {
    NAME_NONE = 0,
    NAME_ADSB,  /* DF17/18 parity good at 1090 */
    NAME_MODES, /* DF11 parity good at 1090 */
    NAME_SSR,   /* 1030 interrogations (SSR, TCAS, IFF): mode A/C (P1-P3 8 / 21 us with P2) or Mode S P1-P2-P6 at 1030 */
    NAME_DME,   /* 3.5 us pairs 12 / 30 / 36 us apart in 960-1215 */
};

inline Name name_of(const Result& r, uint32_t f_khz) {
    if (f_khz >= 1089000 && f_khz <= 1091000) {
        if (r.es_ok >= 1) return NAME_ADSB;
        if (r.acq_ok >= 2) return NAME_MODES;
        return NAME_NONE;
    }
    if (f_khz >= 1029000 && f_khz <= 1031000)
        return ((r.ssr_a + r.ssr_c >= 5 && r.ssr_p2 >= 3) || r.ssr_s >= 3) ? NAME_SSR : NAME_NONE;
    if (f_khz >= 960000 && f_khz <= 1215000 && r.dme_x + r.dme_y >= 20) return NAME_DME;
    return NAME_NONE;
}

inline const char* name_label(Name n) {
    switch (n) {
        case NAME_ADSB:
            return "ADS-B";
        case NAME_MODES:
            return "Mode S";
        case NAME_SSR:
            return "1030 interrogator";
        case NAME_DME:
            return "DME/TACAN";
        default:
            return "";
    }
}

/* The park: feed() every buffer, then finish() once. */
class Analyser {
   public:
    void begin() {
        res_ = Result{};
        n_ = 0;
        floor_ = 0;
        floor_acc_ = 0;
        floor_cnt_ = 0;
        in_pulse_ = false;
        npend_ = 0;
        nfr_ = 0;
        nprev_ = 0;
        busy_until_ = 0;
        for (auto& m : mag_) m = 0;
    }

    /* Per sample: |x|^2 into the ring, the floor's block sums, the pulse
     * state; the running values stay in registers, and a pulse's end calls
     * out (end_pulse) with them written back. */
    void feed(const int8_t* iq, size_t count) {
        uint32_t n = n_, fl = floor_, acc = floor_acc_, cnt = floor_cnt_, pk = peak_, pk_at = peak_at_, big = res_.peak;
        bool inp = in_pulse_;
        uint32_t lim = fl ? 4 * fl : 0xFFFFFFFFu, thr = fl ? kThreshold * fl : 0xFFFFFFFFu;
        for (size_t i = 0; i < count; i++, n++) {
            const int32_t re = iq[2 * i], im = iq[2 * i + 1];
            const uint32_t m = static_cast<uint32_t>(re * re + im * im); /* <= 32768 */
            mag_[n & kRingMask] = static_cast<uint16_t>(m);
            if (m > big) big = m;
            if (m >= 16129 && (re == 127 || re == -128 || im == 127 || im == -128)) res_.clip++;
            if (m < lim) {
                acc += m;
                cnt++;
            }
            if ((n & 1023) == 1023) {
                if (cnt) {
                    const uint32_t mean = acc / cnt;
                    fl = fl ? (7 * fl + mean + 7) / 8 : (mean ? mean : 1);
                    lim = 4 * fl;
                    thr = kThreshold * fl;
                }
                acc = 0;
                cnt = 0;
            }
            if (!inp) {
                if (m > thr) {
                    inp = true;
                    pk = m;
                    pk_at = n;
                }
            } else if (m > pk) {
                pk = m;
                pk_at = n;
            } else if ((m < thr && m * 4 < pk) || n - pk_at > 2048) { /* the end, or a carrier, not a pulse */
                n_ = n;
                floor_ = fl;
                peak_ = pk;
                peak_at_ = pk_at;
                end_pulse(n);
                inp = false;
            }
        }
        n_ = n;
        floor_ = fl;
        floor_acc_ = acc;
        floor_cnt_ = cnt;
        peak_ = pk;
        peak_at_ = pk_at;
        in_pulse_ = inp;
        res_.peak = big;
        res_.samples = n;
        flush(false);
    }

    const Result& finish() {
        if (in_pulse_) end_pulse(n_ - 1);
        flush(true);
        pri();
        res_.floor = floor_;
        return res_;
    }

    const Result& result() const { return res_; }

   private:
    struct P {
        uint32_t t; /* leading edge (half amplitude), sample */
        uint16_t w; /* samples at or above half amplitude */
    };

    /* Floor: mean of the samples below 4x the floor in 1024 sample blocks
     * (feed); the first block seeds it with its plain mean. */
    uint32_t at(uint32_t n) const { return mag_[n & kRingMask]; }

    void end_pulse(uint32_t now) {
        in_pulse_ = false;
        const uint32_t q = peak_ / 4;
        uint32_t l = peak_at_, r = peak_at_;
        while (now - l < kRing - 64 && l != 0 && at(l - 1) >= q) l--;
        while (r + 1 < now && at(r + 1) >= q) r++;
        const uint32_t w = r - l + 1;
        res_.pulses++;
        res_.width[w < kWidthBins - 1 ? w : kWidthBins - 1]++;
        const P p{l, static_cast<uint16_t>(w > 65535 ? 65535 : w)};
        if (res_.kept < kKeep) keep_[res_.kept++] = p.t;
        pairs(p);
        flush(false);
        if (w <= 8) candidate(l);
        prev_[nprev_ % kPrev] = p;
        nprev_++;
    }

    /* SSR and DME pairs against the pulses of the last 40 us. */
    static constexpr size_t kPrev = 16;
    void pairs(const P& p) {
        const bool narrow = p.w >= 2 && p.w <= 5;  /* 0.5 .. 1.25 us */
        const bool dme = p.w >= 11 && p.w <= 18;   /* 2.75 .. 4.5 us */
        const bool p6s = p.w >= 62 && p.w <= 68;   /* 16.25 us +- 0.75 */
        const bool p6l = p.w >= 118 && p.w <= 124; /* 30.25 us +- 0.75 */
        const size_t n = nprev_ < kPrev ? nprev_ : kPrev;
        for (size_t k = 1; k <= n; k++) {
            const P& o = prev_[(nprev_ - k) % kPrev];
            const uint32_t d = p.t - o.t;
            if (d > 160) break;
            const bool o_narrow = o.w >= 2 && o.w <= 5;
            if (narrow && o_narrow && (near(d, 32) || near(d, 84))) {
                /* nothing between the two but a P2 2 us after P1 */
                bool clean = true, p2 = false;
                for (size_t j = 1; j < k; j++) {
                    const P& b = prev_[(nprev_ - j) % kPrev];
                    if (near(b.t - o.t, 8) && b.w >= 2 && b.w <= 5)
                        p2 = true;
                    else
                        clean = false;
                }
                if (clean) {
                    if (near(d, 32))
                        res_.ssr_a++;
                    else
                        res_.ssr_c++;
                    if (p2) res_.ssr_p2++;
                }
            }
            if ((p6s || p6l) && o_narrow && near(d, 14)) res_.ssr_s++;
            if (dme && o.w >= 11 && o.w <= 18) {
                if (near(d, 48))
                    res_.dme_x++;
                else if (near(d, 120) || near(d, 144))
                    res_.dme_y++;
            }
        }
    }

    static bool near(uint32_t d, uint32_t want) { return d + 1 >= want && d <= want + 1; }

    /* Mode S: a pulse of up to 2 us may open a preamble (its first two
     * pulses can merge); its preamble is tested once its 8 us are in, its
     * frame read once all of it is in. Pulses inside a frame open none. */
    static constexpr size_t kPend = 32;
    static constexpr size_t kFrames = 4;
    void candidate(uint32_t t) {
        if (res_.pre && static_cast<int32_t>(t - busy_until_) < 0) return;
        if (npend_ < kPend)
            pend_[npend_++] = t;
        else
            res_.pend_full++;
    }

    void flush(bool all) {
        size_t keep = 0;
        for (size_t i = 0; i < npend_; i++) {
            const uint32_t t = pend_[i];
            if (!all && n_ - t < 36) {
                pend_[keep++] = t;
                continue;
            }
            if (n_ - t > kRing - 600) continue; /* overwritten */
            if (res_.pre && static_cast<int32_t>(t - busy_until_) < 0) continue;
            uint32_t s = 0;
            if (!preamble(t, s)) continue;
            res_.pre++;
            busy_until_ = s + kModeSLook;
            if (nfr_ < kFrames)
                fr_[nfr_++] = s;
            else
                res_.pend_full++;
        }
        npend_ = keep;
        keep = 0;
        for (size_t i = 0; i < nfr_; i++) {
            const uint32_t s = fr_[i];
            if (!all && n_ - s < kModeSLook) {
                fr_[keep++] = s;
                continue;
            }
            if (n_ - s <= kRing - 64) frame(s);
        }
        nfr_ = keep;
    }

    /* Preamble pulses at s, s+4, s+14, s+18 (2 samples each), the gaps
     * between them and the 12 samples after quiet. s from t-1 to t+1. */
    bool preamble(uint32_t t, uint32_t& start) const {
        static constexpr uint8_t kQuiet[] = {7, 8, 9, 10, 11, 12, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30};
        bool found = false;
        uint32_t best = 0;
        for (uint32_t s = t - 1; s != t + 2; s++) {
            const uint32_t hp[4] = {at(s) + at(s + 1), at(s + 4) + at(s + 5), at(s + 14) + at(s + 15), at(s + 18) + at(s + 19)};
            uint32_t lo = hp[0];
            for (uint32_t h : hp)
                if (h < lo) lo = h;
            if (lo < 2 * kThreshold * floor_) continue;
            uint32_t quiet = 0;
            for (uint8_t q : kQuiet) quiet += at(s + q);
            /* the quiet samples' mean under a quarter of the weakest pulse's (2 samples) */
            if (quiet * 8 > lo * sizeof(kQuiet)) continue;
            /* of the offsets that pass, the one with the most pulse energy (bit halves aligned) */
            const uint32_t e = hp[0] + hp[1] + hp[2] + hp[3];
            if (!found || e > best) {
                found = true;
                best = e;
                start = s;
            }
        }
        return found;
    }

    void frame(uint32_t s) {
        uint8_t bits[14] = {};
        uint32_t n = 112;
        for (uint32_t k = 0; k < n; k++) {
            const uint32_t b = s + 32 + 4 * k;
            const uint32_t a = at(b) + at(b + 1), z = at(b + 2) + at(b + 3);
            if (a > z) bits[k >> 3] |= static_cast<uint8_t>(0x80u >> (k & 7));
            if (k == 4 && !(bits[0] & 0x80)) n = 56; /* DF < 16: short */
        }
        const uint32_t df = bits[0] >> 3;
        const uint32_t rem = modes_syndrome(bits, n);
        if (df == 17 || df == 18) {
            if (rem == 0)
                res_.es_ok++;
            else
                res_.ms_bad++;
        } else if (df == 11) {
            if ((rem & ~0x7Fu) == 0)
                res_.acq_ok++;
            else
                res_.ms_bad++;
        } else {
            res_.unchk++;
        }
        for (auto& x : bits) x = 0; /* nothing of the frame stays */
    }

    /* The three commonest intervals between successive kept pulses of 40 us
     * or more, grouped within 2 us of the first of each group. A pulse's
     * half-amplitude leading edge can lie before the previous pulse's (the
     * fragments of a burst whose envelope fluctuates, OFDM): that interval
     * is negative and is skipped (it wrapped to ~2^30 us before). */
    void pri() {
        const size_t k = res_.kept;
        for (size_t i = 0; i + 1 < k; i++) {
            const int32_t d = static_cast<int32_t>(keep_[i + 1] - keep_[i]);
            if (d < 160) continue;
            const uint32_t us = (static_cast<uint32_t>(d) + 2) / 4;
            int slot = -1;
            for (int j = 0; j < kPriSlots && slot < 0; j++)
                if (pri_n_[j] && (us + 2 >= pri_us_[j] && us <= pri_us_[j] + 2)) slot = j;
            if (slot < 0) {
                for (int j = 0; j < kPriSlots && slot < 0; j++)
                    if (!pri_n_[j]) slot = j;
                if (slot < 0) continue;
                pri_us_[slot] = us;
            }
            if (pri_n_[slot] < 0xFFFF) pri_n_[slot]++;
        }
        for (int r = 0; r < 3; r++) {
            int best = -1;
            for (int j = 0; j < kPriSlots; j++)
                if (pri_n_[j] >= 2 && (best < 0 || pri_n_[j] > pri_n_[best])) best = j;
            if (best < 0) break;
            res_.pri_us[r] = pri_us_[best];
            res_.pri_n[r] = pri_n_[best];
            pri_n_[best] = 0;
        }
        for (int j = 0; j < kPriSlots; j++) pri_n_[j] = 0;
    }

    static constexpr int kPriSlots = 24;

    Result res_{};
    uint16_t mag_[kRing]{};
    uint32_t keep_[kKeep]{};
    P prev_[kPrev]{};
    uint32_t pend_[kPend]{};
    uint32_t fr_[kFrames]{};
    uint32_t pri_us_[kPriSlots]{};
    uint16_t pri_n_[kPriSlots]{};
    uint32_t n_{0};
    uint32_t floor_{0}, floor_acc_{0}, floor_cnt_{0};
    uint32_t peak_{0}, peak_at_{0};
    size_t nprev_{0}, npend_{0}, nfr_{0};
    uint32_t busy_until_{0};
    bool in_pulse_{false};
};

} /* namespace sigdet::pulse */

#endif /*__SIGDET_PULSE_PARK_HPP__*/
