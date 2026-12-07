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

/* Morse test and Morse-to-text of the Signature Detect fox hunt image (PSDM,
 * MODE_METER with FLAG_MORSE; the app asks for it below 30 MHz). Header
 * only, no ChibiOS (host tested); receive only.
 *
 * Front end: the meter's 4-sums (sigdet_meter.hpp: 4 Msps shifted by -fs/4,
 * the target at DC, 4 samples summed: 1 Msps; kept by add4(), run by cic()
 * after the meter's loop) into a 3rd order CIC decimating by 32: 31,250
 * complex samples a second, flat to a few kHz, the aliases of a narrow
 * channel in nulls (>= 60 dB down; the 4-sum's own nulls take the ones at
 * 1 MHz multiples, ~50 dB at +-3 kHz from them). On the M4 a frame is done
 * in 6 pieces, one a DMA buffer (step()): window, FFT, analysis.
 *
 * Frames: a 256 point FFT (Hann, 8.2 ms, bins 122 Hz, noise bandwidth
 * 183 Hz: about a CW filter) every 128 samples (4.096 ms). Per frame:
 * - noise per bin: the median of +-40 bins (+-4.9 kHz) without the tracked
 *   bin's main lobe, smoothed;
 * - the tracked bin: the strongest (peak held over ~1 s) of +-10 bins
 *   (+-1.2 kHz: a target off by that much is still found), switched only to
 *   one 2 dB stronger;
 * - its level, a moving average over ~1/3 dot, in dB;
 * - mark level "hi": the 95th percentile of the last 4.2 s, or 6 dB under a
 *   peak follower that falls 3 dB/s (a first mark after a silence counts);
 * - key: 8 dB or more of mark level over the noise ("snr", with 6 dB the
 *   key works at all), threshold half way in dB (no lower than 10 dB under
 *   the mark level), hysteresis, and a debounce of ~1/4 dot that keeps the
 *   edge times;
 * - what keys with it: per bin within +-24 the mean power while the key is
 *   down and while it is up (after the edges): narrow = the tracked bin's
 *   keyed power over all keyed power within +-12 bins (CW ~0.5-0.7, voice
 *   far lower), FSK = the most power that comes on in another bin when the
 *   key goes up, over the tracked bin's keyed power;
 * - voice: the power of +-24 bins outside the tracked +-3 over the noise,
 *   smoothed to ~33 ms, sampled every 33 ms over 2.1 s: its mean and spread
 *   in dB.
 *
 * Marks and gaps: in frames. Speed: the last 24 marks split in two (the
 * split of their logs with the least squared error), the medians c1 < c2;
 * the gaps up to twice their 10th percentile are the gaps inside
 * characters, median g1. A dot plus the gap after it is two units whatever
 * the threshold did to the edges: unit u = (c1 + g1) / 2, edge bias
 * b = (c1 - g1) / 2 (a mark reads b too long, a gap b too short).
 *
 * Decoding: a mark over sqrt(c1 c2) is a dash; a gap (+b) of 2 units ends
 * the character, 5 units the word (also while the gap is still going on,
 * at 2.35 and 5.6 units). The stock ITU table (common/morse.hpp) gives the
 * character; no match, or a mark over 5 units, is '*' (C_UNKNOWN). A
 * character is C_SURE only with the verdict Morse and every mark at least
 * 19 % from the dot / dash boundary and every gap clear of the boundaries
 * (1.7..2.35 units; word: 5..5.6); else C_UNSURE. Characters go out only while the verdict
 * is Morse or unknown (not for voice, a steady signal or nothing).
 *
 * Verdict (every 64 frames, 262 ms): Morse when all of: snr >= 8 dB, a mark
 * within max(6 s, 40 units), >= 12 marks in 20 s, the two mark lengths each
 * >= 15 % / 10 % of the marks and 1.8..5 apart, >= 80 % of the marks within
 * a factor 1.41 of theirs, u 24..300 ms (50..4 wpm), |b| <= u/2, dash
 * (c2 - b) / u 2.2..4.5, gaps (+b): >= 30 % in 0.5..2 units, >= 8 % over
 * 2, <= 15 % under 0.5, <= 20 % in 1.65..2.3, FSK < 0.15, narrow >= 0.3,
 * the marks' peak level from one mark to the next moving <= 2.5 dB
 * (smoothed, after >= 8 marks; more: flutter or a fading carrier, WHY_FLAT),
 * <= 25 % of the last >= 6 characters unknown. Twice in a row to become
 * Morse; three failures in a row (or 10 s without a mark) to stop. Else:
 * voice three times in a row (then held through 2 s pauses) when, over the
 * last 2.1 s, the wideband power over the noise has a mean >= 1 dB, a 75th
 * percentile >= 2.5 dB, a spread >= 1.5 dB, >= 6 ups and downs through its
 * mean (+-0.5 dB), and (once the keyed means are known) carries at least 1 %
 * of the tracked bin's keyed power; steady when the key was down >= 90 % of
 * the last 3.1 s with snr >= 8 dB; nothing when snr < 6 dB and the wideband
 * mean < 2 dB; unknown otherwise. */

#ifndef __SIGDET_MORSE_HPP__
#define __SIGDET_MORSE_HPP__

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "morse.hpp" /* the stock ITU code table (morse::morse_ITU) */
#include "sigdet_cw.hpp"
#include "sigdet_meter.hpp" /* PowerMeter::fast_log2 */

namespace sigdet {
namespace cw {

constexpr uint32_t kCicR = 32;     /* CIC decimation of the 1 Msps 4-sums */
constexpr uint32_t kRate = 31250;  /* complex samples a second after it */
constexpr size_t kN = 256;         /* FFT length: 8.192 ms, bins 122.07 Hz */
constexpr size_t kHop = 128;       /* frame step: 4.096 ms */
constexpr float kFrameMs = 4.096f; /* ms per frame */
constexpr float kBinHz = 122.0703125f;
constexpr int kSearch = 10; /* tracked bin within +-10 (+-1.2 kHz) */
constexpr size_t kSpec = 2 * kSearch + 1;
constexpr int kKeyed = 24;               /* keyed / unkeyed means over +-24 bins */
constexpr int kNarrow = 12;              /* narrow: keyed power within +-12 bins of the tracked one */
constexpr int kNoise = 40;               /* noise floor over +-40 bins */
constexpr size_t kEvalFrames = 64;       /* one report per 64 frames (262 ms) */
constexpr size_t kMaxChars = 12;         /* characters per report */
constexpr uint32_t kWindowFrames = 4883; /* 20 s */

struct Report {
    uint8_t verdict{V_OFF};
    uint8_t why{WHY_WEAK};
    uint8_t flags{0};
    uint8_t nchars{0};
    uint16_t wpm10{0};      /* speed, 0.1 wpm (0: not known) */
    uint16_t marks{0};      /* marks in the last 20 s */
    int16_t snr_cdb{0};     /* mark level over the noise in the tracked bin, centi-dB */
    int16_t nf_cdb{-12000}; /* noise per bin re full scale (a tone of |x| = 128: 0 dB) */
    int16_t off_hz{0};      /* tracked bin - target */
    uint16_t key_bits{0};   /* key down per 4 frames (16.4 ms), the newest in bit 0 */
    int8_t spec[kSpec]{};   /* peak held level of the search bins over the noise, dB 0..60 */
    char chars[kMaxChars]{};
    uint8_t cflags[kMaxChars]{};
};

class MorseRx {
   public:
    MorseRx() {
        /* sin(2 pi k / 256), k = 0..64 */
        static constexpr float kSin[65] = {
            0.000000000f, 0.024541229f, 0.049067674f, 0.073564564f, 0.098017140f, 0.122410675f, 0.146730474f, 0.170961889f,
            0.195090322f, 0.219101240f, 0.242980180f, 0.266712757f, 0.290284677f, 0.313681740f, 0.336889853f, 0.359895037f,
            0.382683432f, 0.405241314f, 0.427555093f, 0.449611330f, 0.471396737f, 0.492898192f, 0.514102744f, 0.534997620f,
            0.555570233f, 0.575808191f, 0.595699304f, 0.615231591f, 0.634393284f, 0.653172843f, 0.671558955f, 0.689540545f,
            0.707106781f, 0.724247083f, 0.740951125f, 0.757208847f, 0.773010453f, 0.788346428f, 0.803207531f, 0.817584813f,
            0.831469612f, 0.844853565f, 0.857728610f, 0.870086991f, 0.881921264f, 0.893224301f, 0.903989293f, 0.914209756f,
            0.923879533f, 0.932992799f, 0.941544065f, 0.949528181f, 0.956940336f, 0.963776066f, 0.970031253f, 0.975702130f,
            0.980785280f, 0.985277642f, 0.989176510f, 0.992479535f, 0.995184727f, 0.997290457f, 0.998795456f, 0.999698819f,
            1.000000000f};
        auto sin_t = [](size_t k) {
            k &= kN - 1;
            const size_t q = k >> 6, r = k & 63;
            const float s = (q & 1) ? kSin[64 - r] : kSin[r];
            return q >= 2 ? -s : s;
        };
        for (size_t n = 0; n < kN; n++) hann_[n] = 0.5f - 0.5f * sin_t(n + 64);
        for (size_t k = 0; k < kN / 2; k++) {
            twr_[k] = sin_t(k + 64); /* cos */
            twi_[k] = -sin_t(k);
        }
        reset();
    }

    /* A new frequency: everything starts again. */
    void reset() {
        ia1_ = ia2_ = ia3_ = ib1_ = ib2_ = ib3_ = 0;
        za1_ = za2_ = za3_ = zb1_ = zb2_ = zb3_ = 0;
        dec_ = 0;
        n4_ = 0;
        stage_ = 0;
        wpos_ = 0;
        fresh_ = 0;
        nsamp_ = 0;
        warm_ = 0;
        frame_ = 0;
        nf_ = 0.0f;
        std::fill(std::begin(s4_), std::end(s4_), 0.0f);
        std::fill(std::begin(hold_), std::end(hold_), 0.0f);
        cur_ = 0;
        std::fill(std::begin(ma_), std::end(ma_), 0.0f);
        ma_pos_ = 0;
        ma_len_ = 3;
        std::fill(std::begin(hist_), std::end(hist_), 0);
        hpos_ = 0;
        nh_ = 0;
        pk_ = -200.0f;
        hi_ = -200.0f;
        nf_db_ = -200.0f;
        raw_ = key_ = false;
        pend_ = 0;
        flip_at_ = edge_at_ = 0;
        debounce_ = 2;
        nmarks_ = nspaces_ = 0;
        mpos_ = spos_ = 0;
        last_mark_end_ = 0;
        have_mark_ = false;
        have_speed_ = false;
        c1_ = c2_ = 0.0f;
        u_ = 0.0f;
        b_ = 0.0f;
        n1_ = n2_ = 0;
        spread_ = 0.0f;
        code_ = 0;
        clen_ = 0;
        cover_ = false;
        cunsure_ = false;
        char_open_ = false;
        word_open_ = false;
        retrack();
        flat_ = pk_prev_ = 0.0f;
        flat_n_ = 0;
        wx_ = 0.0f;
        mark_pk_ = -200.0f;
        mark_weak_ = prev_weak_ = false;
        /* the key's state from the old frequency: a gap counted "hot"
         * there would mark the first character here unsure */
        gap_hot_ = 0;
        thr_ = 0.0f;
        mark_min_ = 0.0f;
        mark_frames_ = 0;
        has_held_ = false;
        held_c_ = 0;
        held_f_ = 0;
        w_s_ = 0.0f;
        wmean_ = wspread_ = wp75_ = 0.0f;
        std::fill(std::begin(wring_), std::end(wring_), 0.0f);
        wn_ = wpos_ring_ = 0;
        kon_ = 0;
        std::fill(std::begin(kon_ring_), std::end(kon_ring_), 0);
        kon_n_ = kon_pos_ = 0;
        kb_ = 0;
        kb_acc_ = kb_n_ = 0;
        eval_n_ = 0;
        verdict_ = V_OFF;
        why_ = WHY_WEAK;
        ok_run_ = fail_run_ = voice_run_ = 0;
        wcross_ = 0;
        voice_off_ = 0;
        std::fill(std::begin(valid_), std::end(valid_), 0);
        nvalid_ = vpos_ = 0;
        qhead_ = qtail_ = 0;
        report_ready_ = false;
    }

    /* One 4-sum of the meter (sigdet_meter.hpp feed): kept for cic(), which
     * runs after the meter's loop (the CIC's state stays in registers there;
     * in the meter's loop it cost ~5 cycles a sample). */
    void add4(int32_t a, int32_t b) {
        if (n4_ < k4) {
            a4_[n4_] = static_cast<int16_t>(a);
            b4_[n4_] = static_cast<int16_t>(b);
            n4_++;
        }
    }

    /* The 4-sums kept since the last call through the CIC: every 32nd a
     * sample out. Wrapping uint32 arithmetic (the CIC's output fits: 10 bits
     * in, 15 of gain). */
    void cic() {
        uint32_t ia1 = ia1_, ia2 = ia2_, ia3 = ia3_, ib1 = ib1_, ib2 = ib2_, ib3 = ib3_;
        uint32_t dec = dec_;
        for (size_t k = 0; k < n4_; k++) {
            ia1 += static_cast<uint32_t>(static_cast<int32_t>(a4_[k]));
            ia2 += ia1;
            ia3 += ia2;
            ib1 += static_cast<uint32_t>(static_cast<int32_t>(b4_[k]));
            ib2 += ib1;
            ib3 += ib2;
            if (++dec < kCicR) continue;
            dec = 0;
            const uint32_t a1 = ia3 - za1_, a2 = a1 - za2_, a3 = a2 - za3_;
            za1_ = ia3;
            za2_ = a1;
            za3_ = a2;
            const uint32_t b1 = ib3 - zb1_, b2 = b1 - zb2_, b3 = b2 - zb3_;
            zb1_ = ib3;
            zb2_ = b1;
            zb3_ = b2;
            /* gain 4 x 32^3 = 2^17 on |x| <= 128: a full scale tone reads 1 */
            constexpr float kScale = 1.0f / 16777216.0f;
            push(static_cast<float>(static_cast<int32_t>(a3)) * kScale, static_cast<float>(static_cast<int32_t>(b3)) * kScale);
        }
        ia1_ = ia1, ia2_ = ia2, ia3_ = ia3, ib1_ = ib1, ib2_ = ib2, ib3_ = ib3;
        dec_ = dec;
        n4_ = 0;
    }

    /* One 31,250 Hz complex sample (add4's output; the host tests' input). */
    void push(float i, float q) {
        xr_[wpos_] = i;
        xi_[wpos_] = q;
        wpos_ = (wpos_ + 1) & (kRing - 1);
        fresh_++;
        if (nsamp_ < kN) nsamp_++;
    }

    bool frame_due() const { return nsamp_ >= kN && fresh_ >= kHop; }

    /* A frame in pieces, one piece a call (the M4: one a DMA buffer, so no
     * buffer's work runs over its 512 us): the window, the FFT two levels
     * at a time, the analysis. 6 calls a frame; a frame is 8 buffers. True
     * when a frame was finished. */
    bool step() {
        if (stage_ == 0) {
            if (!frame_due()) return false;
            window();
            stage_ = 1;
            return false;
        }
        if (stage_ <= 4) {
            fft_levels(2 * (stage_ - 1), 2 * stage_);
            stage_++;
            return false;
        }
        stage_ = 0;
        analyse();
        return true;
    }

    /* One whole frame at once (the host tests); nothing when no frame is
     * due (step() would wait at its first piece for ever). */
    void process_frame() {
        if (stage_ == 0 && !frame_due()) return;
        while (!step()) {
        }
    }

   private:
    uint8_t stage_{0};

    /* The newest kN samples up to kHop after the last frame, windowed, in
     * bit reversed order. */
    void window() {
        fresh_ -= kHop;
        const uint32_t end = (wpos_ - fresh_) & (kRing - 1);
        uint32_t idx = (end - kN) & (kRing - 1);
        for (size_t n = 0; n < kN; n++) {
            fr_[n] = xr_[idx] * hann_[n];
            fi_[n] = xi_[idx] * hann_[n];
            idx = (idx + 1) & (kRing - 1);
        }
        for (size_t i = 1, j = 0; i < kN; i++) {
            size_t bit = kN >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                std::swap(fr_[i], fr_[j]);
                std::swap(fi_[i], fi_[j]);
            }
        }
    }

    /* FFT levels from..to-1 (8 in all; level l: butterflies 2^l apart). */
    void fft_levels(size_t from, size_t to) {
        for (size_t l = from; l < to; l++) {
            const size_t half = static_cast<size_t>(1) << l, len = half << 1, step = kN / len;
            for (size_t i = 0; i < kN; i += len) {
                for (size_t k = 0; k < half; k++) {
                    const float wr = twr_[k * step], wi = twi_[k * step];
                    const size_t a = i + k, b = a + half;
                    const float tr = fr_[b] * wr - fi_[b] * wi;
                    const float ti = fr_[b] * wi + fi_[b] * wr;
                    fr_[b] = fr_[a] - tr;
                    fi_[b] = fi_[a] - ti;
                    fr_[a] += tr;
                    fi_[a] += ti;
                }
            }
        }
    }

    void analyse() {
        constexpr float kPow = 1.0f / (128.0f * 128.0f); /* sum of the window: a tone of amplitude 1 reads 1 */
        for (int k = -kNoise; k <= kNoise; k++) {
            const size_t bin = static_cast<size_t>(k + static_cast<int>(kN)) & (kN - 1);
            pw_[k + kNoise] = (fr_[bin] * fr_[bin] + fi_[bin] * fi_[bin]) * kPow;
        }
        /* the CIC and the FFT fill up first */
        if (warm_ < 4) {
            warm_++;
            return;
        }
        frame_++;
        noise();
        track();
        key();
        features();
        if (++eval_n_ >= kEvalFrames) {
            eval_n_ = 0;
            evaluate();
        }
    }

   public:
    /* After each step() that finished a frame: true once per kEvalFrames, r filled
     * (the characters decoded since, up to kMaxChars). */
    bool take(Report& r) {
        if (!report_ready_) return false;
        report_ready_ = false;
        r = rep_;
        r.nchars = 0;
        while (qtail_ != qhead_ && r.nchars < kMaxChars) {
            r.chars[r.nchars] = qc_[qtail_];
            r.cflags[r.nchars] = qf_[qtail_];
            r.nchars++;
            qtail_ = (qtail_ + 1) & (kQueue - 1);
        }
        return true;
    }

    /* The window and twiddles (the verifier of PSDM MODE_VERIFY uses them too:
     * sigdet_verify.hpp). */
    const float* hann() const { return hann_; }
    const float* twr() const { return twr_; }
    const float* twi() const { return twi_; }

    /* For the host tests. */
    uint8_t verdict() const { return verdict_; }
    uint8_t why() const { return why_; }
    float unit_ms() const { return have_speed_ ? u_ * kFrameMs : 0.0f; }
    float bias_ms() const { return b_ * kFrameMs; }
    float snr_db() const { return hi_ - nf_db_; }
    int cur_bin() const { return cur_; }
    float narrow() const { return narrow_; }
    float fsk() const { return fsk_; }
    float wmean() const { return wmean_; }
    float wspread() const { return wspread_; }
    float spread() const { return spread_; }
    float flat() const { return flat_; }
    float wp75() const { return wp75_; }
    uint32_t frames() const { return frame_; }
    uint32_t gap_hot() const { return gap_hot_; }

   private:
    static constexpr size_t kRing = 512;
    static constexpr size_t kHist = 1024; /* 4.2 s of levels */
    static constexpr size_t kMarks = 32;
    static constexpr size_t kSpeedMarks = 24;
    static constexpr size_t kQueue = 32;
    static constexpr size_t kWRing = 64;   /* 64 x 8 frames: 2.1 s */
    static constexpr size_t kKonRing = 12; /* 12 reports: 3.1 s */
    static constexpr size_t kValid = 16;
    static constexpr float kQ = 1.5f;    /* histogram steps a dB */
    static constexpr float kQ0 = 150.0f; /* histogram from -150 dB */

    /* CIC */
    uint32_t ia1_{0}, ia2_{0}, ia3_{0}, ib1_{0}, ib2_{0}, ib3_{0};
    uint32_t za1_{0}, za2_{0}, za3_{0}, zb1_{0}, zb2_{0}, zb3_{0};
    uint32_t dec_{0};
    static constexpr size_t k4 = 1024; /* 4-sums a feed (a 2048 sample buffer has 512) */
    int16_t a4_[k4]{}, b4_[k4]{};
    size_t n4_{0};
    /* samples, FFT */
    float xr_[kRing]{}, xi_[kRing]{};
    uint32_t wpos_{0}, fresh_{0}, nsamp_{0};
    float hann_[kN]{}, twr_[kN / 2]{}, twi_[kN / 2]{};
    float fr_[kN]{}, fi_[kN]{};
    float pw_[2 * kNoise + 1]{};
    float tmp_[2 * kNoise + 1]{};
    uint8_t warm_{0};
    uint32_t frame_{0};
    /* noise, tracking */
    float nf_{0.0f}, nf_db_{-200.0f};
    float s4_[kSpec]{}, hold_[kSpec]{};
    int cur_{0};
    /* key */
    float ma_[16]{};
    uint8_t ma_pos_{0}, ma_len_{3};
    uint8_t hq_[kHist]{};
    uint16_t hist_[256]{};
    uint32_t hpos_{0}, nh_{0};
    float pk_{-200.0f}, hi_{-200.0f};
    bool raw_{false}, key_{false};
    float thr_{0.0f};
    uint32_t pend_{0}, flip_at_{0}, edge_at_{0};
    uint32_t debounce_{2};
    /* marks and gaps */
    uint16_t mdur_[kMarks]{};
    uint32_t mend_[kMarks]{};
    uint16_t sdur_[kMarks]{};
    uint32_t nmarks_{0}, nspaces_{0};
    uint32_t mpos_{0}, spos_{0};
    uint32_t last_mark_end_{0};
    bool have_mark_{false};
    /* speed */
    bool have_speed_{false};
    float c1_{0.0f}, c2_{0.0f}, u_{0.0f}, b_{0.0f};
    uint32_t n1_{0}, n2_{0};
    float spread_{0.0f};
    /* decoder */
    uint8_t code_{0}, clen_{0};
    bool cover_{false}, cunsure_{false}, char_open_{false}, word_open_{false};
    char qc_[kQueue]{};
    uint8_t qf_[kQueue]{};
    uint32_t qhead_{0}, qtail_{0};
    uint8_t valid_[kValid]{};
    uint32_t nvalid_{0}, vpos_{0};
    /* features */
    float on_[2 * kKeyed + 1]{}, off_[2 * kKeyed + 1]{};
    uint32_t on_n_{0}, off_n_{0};
    float narrow_{0.0f}, fsk_{0.0f};
    float flat_{0.0f}, pk_prev_{0.0f};
    uint32_t flat_n_{0};
    float wx_{0.0f};
    float mark_pk_{-200.0f};
    float mark_min_{0.0f}; /* lowest level inside the mark, its edges left out */
    float mark_v_[16]{};   /* the mark's last levels (the edge delay) */
    uint32_t mark_frames_{0};
    uint32_t gap_hot_{0}; /* frames of the gap near the threshold (a mark lost in a fade?) */
    bool mark_weak_{false}, prev_weak_{false};
    bool has_held_{false};
    char held_c_{0};
    uint8_t held_f_{0};
    float w_s_{0.0f};
    float wring_[kWRing]{};
    uint32_t wn_{0}, wpos_ring_{0};
    float wmean_{0.0f}, wspread_{0.0f}, wp75_{0.0f};
    uint32_t wcross_{0};
    uint32_t kon_{0};
    uint8_t kon_ring_[kKonRing]{};
    uint32_t kon_n_{0}, kon_pos_{0};
    uint16_t kb_{0};
    uint8_t kb_acc_{0}, kb_n_{0};
    /* verdict */
    uint32_t eval_n_{0};
    uint8_t verdict_{V_OFF}, why_{WHY_WEAK};
    uint8_t ok_run_{0}, fail_run_{0}, voice_run_{0}, voice_off_{0};
    Report rep_{};
    bool report_ready_{false};

    static float db(float p) { return p > 1e-15f ? 3.0103f * PowerMeter::fast_log2(p) : -150.0f; }
    static float log2f_(float x) { return PowerMeter::fast_log2(x); }
    float pw(int k) const { return pw_[k + kNoise]; }

    /* Median of the bins away from the tracked one: the mean noise per bin
     * (an exponential's median is ln 2 of its mean). */
    void noise() {
        size_t n = 0;
        for (int k = -kNoise; k <= kNoise; k++)
            if (k < cur_ - 2 || k > cur_ + 2) tmp_[n++] = pw(k);
        std::nth_element(tmp_, tmp_ + n / 2, tmp_ + n);
        const float f = tmp_[n / 2] * 1.442695f;
        if (nf_ <= 0.0f)
            nf_ = f;
        else
            nf_ += (f - nf_) * (1.0f / 32.0f);
        nf_db_ = db(nf_);
    }

    void track() {
        for (int k = -kSearch; k <= kSearch; k++) {
            const size_t i = static_cast<size_t>(k + kSearch);
            s4_[i] += (pw(k) - s4_[i]) * 0.25f;
            const float h = hold_[i] * 0.99591f; /* ~1 s */
            hold_[i] = s4_[i] > h ? s4_[i] : h;
        }
        if ((frame_ & 15) != 0) return;
        size_t best = 0;
        for (size_t i = 1; i < kSpec; i++)
            if (hold_[i] > hold_[best]) best = i;
        const int b = static_cast<int>(best) - kSearch;
        if (b != cur_ && hold_[best] > 1.6f * hold_[static_cast<size_t>(cur_ + kSearch)]) {
            cur_ = b;
            retrack();
        }
    }

    /* A new tracked bin: what keyed with the old one says nothing. */
    void retrack() {
        std::fill(std::begin(on_), std::end(on_), 0.0f);
        std::fill(std::begin(off_), std::end(off_), 0.0f);
        on_n_ = off_n_ = 0;
        narrow_ = fsk_ = 0.0f;
    }

    void key() {
        /* level: moving average over ma_len_ frames */
        ma_[ma_pos_] = pw(cur_);
        ma_pos_ = static_cast<uint8_t>((ma_pos_ + 1) & 15);
        float s = 0.0f;
        for (uint8_t i = 1; i <= ma_len_; i++) s += ma_[(ma_pos_ - i) & 15];
        const float v = db(s / static_cast<float>(ma_len_));
        /* the last 4.2 s of levels */
        int q = static_cast<int>((v + kQ0) * kQ);
        q = q < 0 ? 0 : (q > 255 ? 255 : q);
        if (nh_ == kHist) {
            hist_[hq_[hpos_]]--;
        } else {
            nh_++;
        }
        hq_[hpos_] = static_cast<uint8_t>(q);
        hist_[q]++;
        hpos_ = (hpos_ + 1) & (kHist - 1);
        const uint32_t target = (nh_ * 95 + 99) / 100;
        uint32_t acc = 0;
        int p95 = 0;
        for (; p95 < 255; p95++) {
            acc += hist_[p95];
            if (acc >= target) break;
        }
        const float lv95 = (static_cast<float>(p95) + 0.5f) / kQ - kQ0;
        pk_ = v > pk_ - 0.0123f ? v : pk_ - 0.0123f; /* 3 dB/s */
        hi_ = lv95 > pk_ - 6.0f ? lv95 : pk_ - 6.0f;
        const float snr = hi_ - nf_db_;
        if (snr < 6.0f) {
            raw_ = false;
        } else {
            float thr = nf_db_ + snr * 0.5f;
            if (thr < hi_ - 10.0f) thr = hi_ - 10.0f;
            thr_ = thr;
            const float h = snr * 0.1f > 0.8f ? snr * 0.1f : 0.8f;
            raw_ = raw_ ? v > thr - h : v > thr + h;
        }
        /* debounce: a change counts after debounce_ frames, from its start */
        if (raw_ != key_) {
            if (pend_ == 0) flip_at_ = frame_;
            if (++pend_ >= debounce_) {
                const uint32_t d = flip_at_ - edge_at_;
                if (key_)
                    on_mark(d);
                else if (have_mark_)
                    on_space(d);
                key_ = raw_;
                edge_at_ = flip_at_;
                pend_ = 0;
                if (key_) {
                    have_mark_ = true;
                    mark_pk_ = -200.0f;
                    mark_min_ = 0.0f;
                    /* the frames since the edge started */
                    mark_frames_ = frame_ - flip_at_;
                }
            }
        } else {
            pend_ = 0;
        }
        if (!key_ && pend_ == 0 && (char_open_ || word_open_)) gap_going_on(frame_ - edge_at_);
        /* the key strip: down in 2 or more of 4 frames */
        kb_acc_ += key_ ? 1 : 0;
        if (++kb_n_ == 4) {
            kb_ = static_cast<uint16_t>((kb_ << 1) | (kb_acc_ >= 2 ? 1 : 0));
            kb_acc_ = kb_n_ = 0;
        }
        /* past the falling edge's slope (the level's moving average) */
        if (!key_ && !raw_ && have_mark_ && frame_ - edge_at_ > static_cast<uint32_t>(ma_len_) + 2u && v > thr_ - 2.0f) gap_hot_++;
        if (key_) {
            kon_++;
            if (v > mark_pk_) mark_pk_ = v;
            /* the level ma_len_ + 2 frames ago, once that frame is past the
             * rising edge: at the falling edge the frames still in the delay
             * are its slope, left out */
            const uint32_t lag = static_cast<uint32_t>(ma_len_) + 2;
            mark_v_[mark_frames_ & 15] = v;
            if (mark_frames_ >= 2 * lag) {
                const float old = mark_v_[(mark_frames_ - lag) & 15];
                if (mark_min_ == 0.0f || old < mark_min_) mark_min_ = old;
            }
            mark_frames_++;
        }
    }

    void features() {
        const bool active = hi_ - nf_db_ >= 6.0f;
        const bool settled = key_ == raw_ && pend_ == 0 && frame_ - edge_at_ >= 3;
        if (active && settled) {
            float* acc = key_ ? on_ : off_;
            uint32_t& n = key_ ? on_n_ : off_n_;
            const float a = n == 0 ? 1.0f : 1.0f / 64.0f;
            for (int k = -kKeyed; k <= kKeyed; k++) {
                const size_t i = static_cast<size_t>(k + kKeyed);
                acc[i] += (pw(k) - acc[i]) * a;
            }
            n++;
            if (on_n_ >= 16 && off_n_ >= 16) {
                const size_t c = static_cast<size_t>(cur_ + kKeyed);
                const float mine = on_[c] - off_[c];
                float all = 0.0f, other = 0.0f;
                for (int k = cur_ - kNarrow; k <= cur_ + kNarrow; k++) {
                    const size_t i = static_cast<size_t>(k + kKeyed);
                    const float d = on_[i] - off_[i];
                    if (d > 0.0f) all += d;
                    if (k != cur_ && k >= cur_ - kSearch && k <= cur_ + kSearch && -d > other) other = -d;
                }
                narrow_ = mine > 0.0f && all > 0.0f ? mine / all : 0.0f;
                fsk_ = mine > 0.0f ? other / mine : 1.0f;
            }
        }
        /* wideband power away from the tracked bin (+-4: its sidelobes and
         * key clicks stay out), over the noise */
        float w = 0.0f;
        int n = 0;
        for (int k = -kKeyed; k <= kKeyed; k++)
            if (k < cur_ - 4 || k > cur_ + 4) {
                w += pw(k);
                n++;
            }
        const float wr = nf_ > 0.0f ? w / (static_cast<float>(n) * nf_) : 1.0f;
        const float wx = w - static_cast<float>(n) * nf_;
        wx_ += ((wx > 0.0f ? wx : 0.0f) - wx_) * (1.0f / 64.0f);
        w_s_ += (wr - w_s_) * 0.125f;
        if ((frame_ & 7) == 0) {
            wring_[wpos_ring_] = db(w_s_);
            wpos_ring_ = (wpos_ring_ + 1) & (kWRing - 1);
            if (wn_ < kWRing) wn_++;
        }
    }

    /* ------------------------------------------------------------ marks */

    void on_mark(uint32_t d) {
        mdur_[mpos_] = static_cast<uint16_t>(d > 65535 ? 65535 : d);
        mend_[mpos_] = flip_at_;
        mpos_ = (mpos_ + 1) % kMarks;
        if (nmarks_ < kMarks) nmarks_++;
        last_mark_end_ = flip_at_;
        update_speed();
        /* the element */
        const float df = static_cast<float>(d);
        const float bound = have_speed_ ? sqrt_approx(c1_ * c2_) : 2.0f * c1_guess();
        const bool dah = df > bound;
        const float corr = df - (have_speed_ ? b_ : 0.0f);
        const float unit = have_speed_ ? u_ : c1_guess();
        if (corr > 5.0f * unit) cover_ = true; /* not an element: a long carrier */
        const float r = df / bound;
        if (!have_speed_ || (r > 0.84f && r < 1.19f) || corr < 0.3f * unit) cunsure_ = true;
        /* in a fade (weak, or the level moving within the mark): a mark next
         * to it may be lost */
        const float snr = hi_ - nf_db_;
        const float dip = 4.0f + (snr < 12.0f ? (12.0f - snr) * 0.6f : 0.0f); /* noise moves a weak mark's level too */
        if (mark_pk_ < hi_ - 5.0f || mark_pk_ < thr_ + 3.0f || (mark_min_ != 0.0f && mark_min_ < mark_pk_ - dip)) mark_weak_ = true;
        /* the marks' level from one to the next (flutter moves it, slow QSB
         * hardly) */
        if (nmarks_ >= 2) {
            const float dpk = mark_pk_ > pk_prev_ ? mark_pk_ - pk_prev_ : pk_prev_ - mark_pk_;
            flat_ = flat_n_ ? flat_ + (dpk - flat_) * 0.125f : dpk;
            flat_n_++;
        }
        pk_prev_ = mark_pk_;
        if (clen_ < 7) {
            code_ = static_cast<uint8_t>((code_ << 1) | (dah ? 1 : 0));
            clen_++;
        } else {
            cover_ = true;
        }
        char_open_ = true;
    }

    void on_space(uint32_t d) {
        /* the gap was not clean: a mark may have stayed under the threshold;
         * the characters on both sides are unsure */
        /* (the next mark's rising slope: up to a third of the average's length) */
        if (gap_hot_ >= 2u + ma_len_ / 3u) {
            if (char_open_) cunsure_ = true;
            if (has_held_ && held_f_ == C_SURE) held_f_ = C_UNSURE;
            mark_weak_ = true;
        }
        gap_hot_ = 0;
        sdur_[spos_] = static_cast<uint16_t>(d > 65535 ? 65535 : d);
        spos_ = (spos_ + 1) % kMarks;
        if (nspaces_ < kMarks) nspaces_++;
        const float unit = have_speed_ ? u_ : c1_guess();
        const float g = static_cast<float>(d) + (have_speed_ ? b_ : 0.0f);
        if (char_open_) {
            if (g >= 2.0f * unit) {
                if (g < 2.35f * unit) cunsure_ = true;
                end_char();
            } else if (g >= 1.7f * unit) {
                cunsure_ = true;
            }
        }
        if (word_open_ && g >= 5.0f * unit) space(g < 5.6f * unit ? C_UNSURE : C_SURE);
    }

    /* The gap is still going on (frames since the mark ended). */
    void gap_going_on(uint32_t d) {
        const float unit = have_speed_ ? u_ : c1_guess();
        if (unit <= 0.0f) return;
        const float g = static_cast<float>(d) + (have_speed_ ? b_ : 0.0f);
        if (char_open_ && g >= 2.35f * unit) end_char();
        if (word_open_ && g >= 5.6f * unit) space(C_SURE);
    }

    void end_char() {
        char ch = 0;
        if (!cover_ && clen_) ch = lookup(code_, clen_);
        uint8_t f = C_SURE;
        if (!ch) {
            ch = kUnknownChar;
            f = C_UNKNOWN;
        } else if (cunsure_ || verdict_ != V_MORSE) {
            f = C_UNSURE;
        }
        valid_[vpos_] = f == C_UNKNOWN ? 1 : 0;
        vpos_ = (vpos_ + 1) % kValid;
        if (nvalid_ < kValid) nvalid_++;
        /* A weak mark (a fade) makes this character and both neighbours
         * unsure: a mark lost in the fade splits or changes them. So each
         * character waits for the next one. */
        if (f == C_SURE && (mark_weak_ || prev_weak_)) f = C_UNSURE;
        if (has_held_ && mark_weak_ && held_f_ == C_SURE) held_f_ = C_UNSURE;
        flush_held();
        has_held_ = true;
        held_c_ = ch;
        held_f_ = f;
        prev_weak_ = mark_weak_;
        mark_weak_ = false;
        code_ = clen_ = 0;
        cover_ = cunsure_ = false;
        char_open_ = false;
        word_open_ = true;
    }

    void flush_held() {
        if (!has_held_) return;
        has_held_ = false;
        emit(held_c_, held_f_);
    }

    /* A word space: the held character first. */
    void space(uint8_t f) {
        flush_held();
        emit(' ', f);
        word_open_ = false;
    }

    /* Characters go out while the verdict is Morse, or unknown while it may
     * still be Morse: too few marks yet, a pause, the level fluttering, or
     * patterns not in the table (not: too weak, marks of every length,
     * gaps that are not Morse's, FSK, wideband). */
    bool may_emit() const {
        if (verdict_ == V_MORSE) return true;
        if (verdict_ != V_UNKNOWN) return false;
        return why_ == WHY_FEW || why_ == WHY_IDLE || why_ == WHY_FLAT || why_ == WHY_UNDECODABLE;
    }

    void emit(char c, uint8_t f) {
        if (!may_emit()) return;
        const uint32_t next = (qhead_ + 1) & (kQueue - 1);
        if (next == qtail_) return; /* full: the M0 is not taking them */
        qc_[qhead_] = c;
        qf_[qhead_] = f;
        qhead_ = next;
    }

    /* The stock table: bits 15.. the code MSB first (dash 1), bits 2..0 its
     * length; index 0 is '!'. */
    static char lookup(uint8_t code, uint8_t len) {
        for (size_t i = 0; i < sizeof(morse::morse_ITU) / sizeof(morse::morse_ITU[0]); i++) {
            const uint16_t e = morse::morse_ITU[i];
            if (!e || (e & 7) != len) continue;
            if ((e >> (16 - len)) == code) return static_cast<char>('!' + i);
        }
        return 0;
    }

    /* Before the speed is known: the shortest of the recent marks. */
    float c1_guess() const {
        if (!nmarks_) return 0.0f;
        float m = 65535.0f;
        for (size_t i = 0; i < nmarks_; i++)
            if (mdur_[i] < m) m = mdur_[i];
        return m;
    }

    static float sqrt_approx(float x) {
        /* exp2(log2(x) / 2) by bits, then two Newton steps */
        if (x <= 0.0f) return 0.0f;
        uint32_t bits;
        std::memcpy(&bits, &x, 4);
        bits = (bits >> 1) + 0x1FC00000u;
        float y;
        std::memcpy(&y, &bits, 4);
        y = 0.5f * (y + x / y);
        return 0.5f * (y + x / y);
    }

    void update_speed() {
        const size_t n = nmarks_ < kSpeedMarks ? nmarks_ : kSpeedMarks;
        if (n < 4) return;
        float d[kSpeedMarks], l[kSpeedMarks];
        for (size_t i = 0; i < n; i++) d[i] = mdur_[(mpos_ + kMarks - 1 - i) % kMarks];
        sort(d, n);
        float sl = 0.0f, sl2 = 0.0f;
        for (size_t i = 0; i < n; i++) {
            l[i] = log2f_(d[i] > 0.5f ? d[i] : 0.5f);
            sl += l[i];
            sl2 += l[i] * l[i];
        }
        size_t best = 1;
        float best_e = 1e30f, a = 0.0f, a2 = 0.0f;
        for (size_t s = 1; s < n; s++) {
            a += l[s - 1];
            a2 += l[s - 1] * l[s - 1];
            const float bsum = sl - a, b2 = sl2 - a2;
            const float e = (a2 - a * a / static_cast<float>(s)) + (b2 - bsum * bsum / static_cast<float>(n - s));
            if (e < best_e) {
                best_e = e;
                best = s;
            }
        }
        const float c1 = median_sorted(d, best);
        const float c2 = median_sorted(d + best, n - best);
        const uint32_t n1 = static_cast<uint32_t>(best), n2 = static_cast<uint32_t>(n - best);
        const bool two = n1 >= 2 && n2 >= 2 && c2 >= 1.8f * c1 && c2 <= 5.0f * c1;
        n1_ = n1;
        n2_ = n2;
        if (!two) {
            spread_ = 0.0f;
            return;
        }
        const float l1 = log2f_(c1), l2 = log2f_(c2);
        uint32_t in = 0;
        for (size_t i = 0; i < n; i++) {
            const float dl = l[i] - (i < best ? l1 : l2);
            if (dl <= 0.5f && dl >= -0.5f) in++;
        }
        spread_ = static_cast<float>(in) / static_cast<float>(n);
        /* gaps inside characters: up to twice the 10th percentile */
        float g1 = c1;
        const size_t ng = nspaces_ < kSpeedMarks ? nspaces_ : kSpeedMarks;
        if (ng >= 4) {
            float g[kSpeedMarks];
            for (size_t i = 0; i < ng; i++) g[i] = sdur_[(spos_ + kMarks - 1 - i) % kMarks];
            sort(g, ng);
            const float lim = 2.0f * g[ng / 10];
            size_t k = 0;
            while (k < ng && g[k] <= lim) k++;
            if (k >= 3) g1 = median_sorted(g, k);
        }
        c1_ = c1;
        c2_ = c2;
        u_ = 0.5f * (c1 + g1);
        b_ = 0.5f * (c1 - g1);
        have_speed_ = true;
        /* smoothing ~1/3 dot, debounce ~1/4 dot */
        uint32_t L = static_cast<uint32_t>(u_ / 3.0f + 0.5f);
        ma_len_ = static_cast<uint8_t>(L < 2 ? 2 : (L > 12 ? 12 : L));
        uint32_t g = static_cast<uint32_t>(u_ / 4.0f + 0.5f);
        debounce_ = g < 2 ? 2 : (g > 8 ? 8 : g);
    }

    static void sort(float* v, size_t n) {
        for (size_t i = 1; i < n; i++)
            for (size_t j = i; j > 0 && v[j - 1] > v[j]; j--) std::swap(v[j - 1], v[j]);
    }
    static float median_sorted(const float* v, size_t n) {
        if (!n) return 0.0f;
        return (n & 1) ? v[n / 2] : 0.5f * (v[n / 2 - 1] + v[n / 2]);
    }

    /* ---------------------------------------------------------- verdict */

    uint8_t morse_check(uint32_t& nwin) {
        nwin = 0;
        for (size_t i = 0; i < nmarks_; i++)
            if (frame_ - mend_[i] <= kWindowFrames) nwin++;
        const float snr = hi_ - nf_db_;
        if (snr < 8.0f) return WHY_WEAK;
        const float unit = have_speed_ ? u_ : c1_guess();
        const float idle_lim = 40.0f * unit > 1465.0f ? 40.0f * unit : 1465.0f; /* 6 s */
        if (!have_mark_ || static_cast<float>(frame_ - last_mark_end_) > idle_lim) return WHY_IDLE;
        if (nwin < 12) return WHY_FEW;
        const uint32_t n = n1_ + n2_;
        if (!have_speed_ || spread_ <= 0.0f || n1_ * 100 < n * 15 || n2_ * 100 < n * 10) return WHY_ONE_LEN;
        if (spread_ < 0.8f) return WHY_SPREAD;
        const float u_ms = u_ * kFrameMs;
        if (u_ms < 24.0f || u_ms > 300.0f) return WHY_SPEED;
        const float dash = (c2_ - b_) / u_;
        if (b_ > 0.5f * u_ || b_ < -0.5f * u_ || dash < 2.2f || dash > 4.5f) return WHY_GAPS;
        const size_t ng = nspaces_ < kSpeedMarks ? nspaces_ : kSpeedMarks;
        uint32_t intra = 0, inter = 0, shrt = 0, amb = 0;
        for (size_t i = 0; i < ng; i++) {
            const float g = (static_cast<float>(sdur_[(spos_ + kMarks - 1 - i) % kMarks]) + b_) / u_;
            if (g < 0.5f)
                shrt++;
            else if (g < 2.0f)
                intra++;
            else
                inter++;
            if (g >= 1.65f && g < 2.3f) amb++;
        }
        if (ng < 8 || intra * 100 < ng * 30 || inter * 100 < ng * 8 || shrt * 100 > ng * 15 || amb * 100 > ng * 20) return WHY_GAPS;
        if (on_n_ < 16 || off_n_ < 16) return WHY_FEW;
        if (flat_n_ < 8) return WHY_FEW;
        if (flat_ > 2.5f) return WHY_FLAT;
        if (fsk_ >= 0.15f) return WHY_FSK;
        if (narrow_ < 0.3f) return WHY_WIDE;
        if (nvalid_ < 6) return WHY_FEW;
        uint32_t bad = 0;
        for (size_t i = 0; i < nvalid_; i++) bad += valid_[i];
        if (bad * 4 > nvalid_) return WHY_UNDECODABLE;
        return WHY_OK;
    }

    void evaluate() {
        /* wideband power: mean and spread in dB */
        if (wn_) {
            float s = 0.0f, s2 = 0.0f;
            for (size_t i = 0; i < wn_; i++) {
                s += wring_[i];
                s2 += wring_[i] * wring_[i];
            }
            wmean_ = s / static_cast<float>(wn_);
            const float var = s2 / static_cast<float>(wn_) - wmean_ * wmean_;
            wspread_ = var > 0.0f ? sqrt_approx(var) : 0.0f;
            float t[kWRing];
            std::memcpy(t, wring_, sizeof(float) * wn_);
            std::nth_element(t, t + (wn_ * 3) / 4, t + wn_);
            wp75_ = t[(wn_ * 3) / 4];
            /* ups and downs through the mean (+-0.5 dB): syllables give many,
             * a data mode's slot edge one */
            wcross_ = 0;
            int side = 0;
            for (size_t i = 0; i < wn_; i++) {
                const float d = wring_[(wpos_ring_ + kWRing - wn_ + i) & (kWRing - 1)] - wmean_;
                const int sd = d > 0.5f ? 1 : (d < -0.5f ? -1 : 0);
                if (sd && sd != side) {
                    if (side) wcross_++;
                    side = sd;
                }
            }
        }
        kon_ring_[kon_pos_] = static_cast<uint8_t>(kon_);
        kon_pos_ = (kon_pos_ + 1) % kKonRing;
        if (kon_n_ < kKonRing) kon_n_++;
        kon_ = 0;

        uint32_t nwin = 0;
        const uint8_t why = morse_check(nwin);
        why_ = why;
        const bool ok = why == WHY_OK;
        if (verdict_ == V_MORSE) {
            if (ok) {
                fail_run_ = 0;
            } else {
                const bool short_idle = why == WHY_IDLE && static_cast<float>(frame_ - last_mark_end_) < 2441.0f; /* 10 s */
                if (!short_idle && ++fail_run_ >= 3) verdict_ = V_UNKNOWN;
            }
        } else {
            ok_run_ = ok ? static_cast<uint8_t>(ok_run_ + 1) : 0;
            if (ok_run_ >= 2) {
                verdict_ = V_MORSE;
                fail_run_ = 0;
            }
        }
        if (verdict_ != V_MORSE) {
            const float snr = hi_ - nf_db_;
            /* and, when the tracked bin keys or holds a carrier, at least 1 %
             * of its power (a strong carrier's own skirts are less) */
            const size_t c = static_cast<size_t>(cur_ + kKeyed);
            const float mine = on_[c] - (off_n_ ? off_[c] : nf_);
            const bool wide = on_n_ < 16 || wx_ >= 0.01f * mine;
            const bool voice = wn_ == kWRing && wmean_ >= 1.0f && wp75_ >= 2.5f && wspread_ >= 1.5f && wcross_ >= 6 && wide;
            voice_run_ = voice ? static_cast<uint8_t>(voice_run_ < 255 ? voice_run_ + 1 : 255) : 0;
            /* voice stays through pauses between phrases: 8 reports (2 s) */
            if (voice_run_ >= 3)
                voice_off_ = 8;
            else if (voice_off_ && !voice)
                voice_off_--;
            uint32_t kon = 0;
            for (size_t i = 0; i < kon_n_; i++) kon += kon_ring_[i];
            const bool steady = kon_n_ == kKonRing && kon * 10 >= kon_n_ * kEvalFrames * 9 && snr >= 8.0f;
            if (voice_off_)
                verdict_ = V_VOICE;
            else if (steady)
                verdict_ = V_STEADY;
            else if (snr < 6.0f && wmean_ < 2.0f)
                verdict_ = V_NONE;
            else
                verdict_ = V_UNKNOWN;
        }
        /* the report */
        Report& r = rep_;
        r.verdict = verdict_;
        r.why = why;
        r.flags = static_cast<uint8_t>((key_ ? FLAG_KEY : 0) | (have_speed_ ? FLAG_LOCKED : 0));
        const float u_ms = u_ * kFrameMs;
        r.wpm10 = have_speed_ && u_ms > 1.0f ? static_cast<uint16_t>(12000.0f / u_ms + 0.5f) : 0;
        r.marks = static_cast<uint16_t>(nwin);
        r.snr_cdb = static_cast<int16_t>(clampf((hi_ - nf_db_) * 100.0f, -9900.0f, 9900.0f));
        r.nf_cdb = static_cast<int16_t>(clampf(nf_db_ * 100.0f, -12000.0f, 3000.0f));
        r.off_hz = static_cast<int16_t>(static_cast<float>(cur_) * kBinHz + (cur_ >= 0 ? 0.5f : -0.5f));
        r.key_bits = kb_;
        for (size_t i = 0; i < kSpec; i++) r.spec[i] = static_cast<int8_t>(clampf(db(hold_[i]) - nf_db_ + 0.5f, 0.0f, 60.0f));
        report_ready_ = true;
    }

    static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
};

} /* namespace cw */
} /* namespace sigdet */

#endif /*__SIGDET_MORSE_HPP__*/
