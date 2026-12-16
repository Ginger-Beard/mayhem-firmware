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

/* Wi-Fi OFDM park of Signature Detect (PSDO MODE_WOFDM, HackRF Pro): 802.11
 * a/g/n/ac/ax legacy preambles on a 20 MHz channel at 20 Msps, the channel
 * centre at 0 Hz. Header only, no ChibiOS (host test:
 * firmware/test/baseband/sigdet_wofdm_test.cpp). The result is in
 * common/sigdet_wofdm_park.hpp.
 *
 * Stage A, every sample (feed, baseband thread, ~3 cycles a sample of the
 * 10 a 20 Msps sample allows: dual 16-bit MACs on the M4): power in 16-sample
 * blocks (0.8 us); the floor
 * is the lowest buffer mean of the last 8 DMA buffers; a block 10 dB over the
 * floor after 4 quiet blocks starts a burst: the samples from 48 before its
 * block (in the previous DMA buffer if need be, which the DMA has not
 * overwritten yet) are copied into the snapshot (kSnap) as the buffers come.
 * One snapshot at a time; bursts while one waits are counted and skipped,
 * and after kMaxAnalyses a park only counts. A lost DMA buffer (the image
 * says so: lost()) abandons a snapshot under way (its samples would not be
 * contiguous).
 * Stage B, once per snapshot (step, between DMA buffers; ~0.1-0.2 M cycles,
 * the buffers it overruns are lost and counted, the park's verdict does not
 * need every burst):
 *  key 1  short training field: the normalised lag-16 (0.8 us) correlation
 *         over 112 samples >= 0.75 at its best start, and the lag-8 one at
 *         the same place under half of it (the STF's tones sit on every 4th
 *         subcarrier: lag 8 cancels; a carrier or a narrow signal correlates
 *         at both lags; noise, DSSS and GFSK at neither);
 *  key 2  L-SIG: the long training field found by its known sequence (both
 *         copies), the frequency offset from the STF then the LTF, the
 *         channel from the two LTF symbols, the SIGNAL symbol equalised and
 *         pilot-phase corrected, 48 BPSK soft bits deinterleaved, Viterbi
 *         (K = 7, 133/171) to 24 bits: the rate one of the 8 legal codes,
 *         the reserved bit 0, even parity over bits 0-16, the 6 tail bits 0,
 *         a length >= 1, and the re-encoded bits within 6 of the 48 hard
 *         decisions.
 * A burst with both keys is a Wi-Fi OFDM preamble. Only the L-SIG's rate and
 * length are kept, as counts (a rate histogram, the length's sum); nothing
 * after the SIGNAL symbol is looked at: no MAC header, address or frame. */

#ifndef __SIGDET_WOFDM_HPP__
#define __SIGDET_WOFDM_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_wofdm_park.hpp"
#include "sigdet_ms_dsp.hpp"

namespace sigdet {
namespace wofdm {

class Analyser {
   public:
    static constexpr size_t kBlk = 16;     /* power block, 0.8 us */
    static constexpr size_t kPre = 48;     /* samples kept before the burst's first block */
    static constexpr size_t kSnap = 560;   /* pre + STF 160 + LTF 160 + SIG 80 + slack */
    static constexpr size_t kFloorBufs = 8;
    static constexpr uint32_t kOnX = 10;   /* 10 dB over the floor */
    static constexpr int kQuiet = 4;       /* blocks under 3 dB over the floor before a start */
    static constexpr uint16_t kMaxAnalyses = 64; /* stage B runs a park at most (~1.3 ms each; on air most bursts at 2.4 GHz are not OFDM) */

    Analyser() = default;
    Analyser(const Analyser&) = delete;
    Analyser& operator=(const Analyser&) = delete;

    /* sum of I^2 + Q^2 over 16 IQ pairs (32 bytes, 4-byte aligned) */
    static int32_t block_power(const int8_t* p) {
#if defined(__ARM_ARCH_7EM__)
        const uint32_t* w = reinterpret_cast<const uint32_t*>(p);
        int32_t e = 0;
        for (int i = 0; i < 8; i++) {
            const uint32_t v = w[i];
            uint32_t lo, hi;
            __asm__("sxtb16 %0, %1" : "=r"(lo) : "r"(v));
            __asm__("sxtb16 %0, %1, ror #8" : "=r"(hi) : "r"(v));
            __asm__("smlad %0, %1, %1, %2" : "=r"(e) : "r"(lo), "r"(e));
            __asm__("smlad %0, %1, %1, %2" : "=r"(e) : "r"(hi), "r"(e));
        }
        return e;
#else
        int32_t e = 0;
        for (size_t k = 0; k < 2 * kBlk; k++) e += p[k] * p[k];
        return e;
#endif
    }

    /* The image lost a DMA buffer: a snapshot under way would not be contiguous. */
    void lost() {
        if (snapping_) {
            snapping_ = false;
            snap_n_ = 0;
            if (res_.torn < 0xFFFF) res_.torn++;
        }
    }

    void begin(uint32_t park_samples) {
        if (!ready_) make_tables();
        park_ = park_samples;
        total_ = 0;
        snap_n_ = 0;
        snapping_ = false;
        pending_ = false;
        quiet_ = 0;
        nfl_ = 0;
        for (auto& f : floors_) f = 0;
        floor_ = 0;
        res_ = Result{};
    }

    /* One DMA buffer (n IQ pairs) and the one before it (prev, n_prev pairs: the DMA ring has not reused it
     * yet; nullptr at the park's start). True once the park's samples are in. */
    bool feed(const int8_t* iq, size_t n, const int8_t* prev, size_t n_prev) {
        if (total_ >= park_) return true;
        size_t from = 0;
        if (snapping_) from = copy_on(iq, n, 0);
        uint32_t sum = 0;
        const size_t nb = n / kBlk;
        for (size_t b = 0; b < nb; b++) {
            const int32_t e = block_power(iq + 2 * b * kBlk);
            sum += static_cast<uint32_t>(e);
            if (!floor_) continue; /* the first buffer only learns */
            const uint32_t ue = static_cast<uint32_t>(e);
            if (ue > kOnX * floor_) {
                if (quiet_ >= kQuiet && b * kBlk >= from) start_burst(iq, n, prev, n_prev, b * kBlk);
                quiet_ = 0;
            } else if (ue < 2 * floor_) {
                if (quiet_ < 255) quiet_++;
            } else {
                quiet_ = 0;
            }
        }
        /* the floor: the lowest of the last kFloorBufs buffers' block means */
        const uint32_t mean = nb ? sum / static_cast<uint32_t>(nb) : 0;
        floors_[nfl_++ % kFloorBufs] = mean ? mean : 1;
        uint32_t lo = 0xFFFFFFFFu;
        const size_t have = nfl_ < kFloorBufs ? nfl_ : kFloorBufs;
        for (size_t i = 0; i < have; i++)
            if (floors_[i] < lo) lo = floors_[i];
        floor_ = lo;
        res_.floor = floor_;
        total_ += static_cast<uint32_t>(n);
        res_.samples = total_;
        return total_ >= park_;
    }

    /* A snapshot waits for stage B. */
    bool pending() const { return pending_; }
    /* Stage B on the waiting snapshot; then the next burst may be taken. */
    void step() {
        if (!pending_) return;
        analyse();
        pending_ = false;
    }

    const Result& result() const { return res_; }
    Result& result() { return res_; }

   private:
    using cpx = ms::cpx;

    void start_burst(const int8_t* iq, size_t n, const int8_t* prev, size_t n_prev, size_t at) {
        if (snapping_ || pending_ || res_.sig_seen + res_.stf_fail >= kMaxAnalyses) {
            if (res_.busy < 0xFFFF) res_.busy++;
            return;
        }
        if (res_.bursts < 0xFFFF) res_.bursts++;
        snap_n_ = 0;
        /* the kPre samples before the block: from the previous buffer if the block is near this one's start */
        if (at < kPre) {
            const size_t need = kPre - at;
            if (!prev || n_prev < need) return; /* the park's first buffer: no history */
            std::memcpy(snap_, prev + 2 * (n_prev - need), 2 * need);
            snap_n_ = need;
            at = 0;
        } else {
            at -= kPre;
        }
        snapping_ = true;
        copy_on(iq, n, at);
    }
    /* copies from iq[at..] into the snapshot; returns where copying stopped in this buffer */
    size_t copy_on(const int8_t* iq, size_t n, size_t at) {
        size_t c = kSnap - snap_n_;
        if (c > n - at) c = n - at;
        std::memcpy(snap_ + 2 * snap_n_, iq + 2 * at, 2 * c);
        snap_n_ += c;
        if (snap_n_ >= kSnap) {
            snapping_ = false;
            pending_ = true;
        }
        return at + c;
    }

    /* ---------------------------------------------------------- tables */
    static int data_sc(int i) { /* the 48 data subcarriers of -26..26 without 0, +-7, +-21, in order */
        static constexpr int8_t kSc[48] = {-26, -25, -24, -23, -22, -20, -19, -18, -17, -16, -15, -14, -13, -12, -11, -10,
                                           -9, -8, -6, -5, -4, -3, -2, -1, 1, 2, 3, 4, 5, 6, 8, 9,
                                           10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 22, 23, 24, 25, 26};
        return kSc[i];
    }
    SIGDET_MS_COLD void make_tables() {
        static constexpr int8_t kLtf[53] = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                                            1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1};
        for (int k = -26; k <= 26; k++) ltf_f_[k + 26] = kLtf[k + 26];
        /* the LTF's 64-sample time-domain symbol (the correlator's template, conjugated) */
        cpx x[64];
        for (auto& v : x) v = cpx{0.0f, 0.0f};
        for (int k = -26; k <= 26; k++) x[(k + 64) & 63] = cpx{static_cast<float>(ltf_f_[k + 26]), 0.0f};
        fft_.run(x, 64, true);
        float e = 0.0f;
        for (auto& v : x) e += ms::cmag2(v);
        const float g = 1.0f / std::sqrt(e);
        for (int i = 0; i < 64; i++) ltf_t_[i] = cpx{x[i].re * g, -x[i].im * g};
        for (uint32_t r = 0; r < 128; r++) enc_[r] = enc_calc(r);
        ready_ = true;
    }

    /* ---------------------------------------------------------- stage B */
    cpx s(size_t n) const { return cpx{static_cast<float>(snap_[2 * n]), static_cast<float>(snap_[2 * n + 1])}; }

    /* normalised lag-L correlation over len samples from t, and its sum (for the frequency offset) */
    float lagcorr(size_t t, size_t L, size_t len, cpx* sum) const {
        float re = 0.0f, im = 0.0f, e1 = 0.0f, e2 = 0.0f;
        for (size_t n = t; n < t + len; n++) {
            const cpx a = s(n), b = s(n + L);
            re += a.re * b.re + a.im * b.im; /* a conj(b) */
            im += a.im * b.re - a.re * b.im;
            e1 += ms::cmag2(a);
            e2 += ms::cmag2(b);
        }
        if (sum) *sum = cpx{re, im};
        const float d = std::sqrt(e1 * e2);
        return d > 0.0f ? std::sqrt(re * re + im * im) / d : 0.0f;
    }

    void analyse() {
        /* key 1: the STF over 112 samples (7 periods), the start searched in steps of 4 */
        float best = 0.0f;
        size_t t0 = 0;
        for (size_t t = 16; t <= 96; t += 4) {
            const float m = lagcorr(t, 16, 112, nullptr);
            if (m > best) {
                best = m;
                t0 = t;
            }
        }
        cpx c16;
        const float m16 = lagcorr(t0, 16, 112, &c16);
        const float m8 = lagcorr(t0, 8, 112, nullptr);
        hist(res_.stf_hist, m16);
        const bool stf = m16 >= 0.75f && m8 < 0.5f * m16;
        if (!stf) {
            if (res_.stf_fail < 0xFFFF) res_.stf_fail++;
            return;
        }
        if (res_.stf_ok < 0xFFFF) res_.stf_ok++;
        /* coarse offset from the STF: the phase of x[n] x*[n+16] is -2 pi f 16 / fs */
        float w = -ms::fast_atan2(c16.im, c16.re) / 16.0f; /* rad a sample */
        /* the LTF: its first copy expected 160 + 32 samples after the STF's start; t0 is within ~16 of that
         * start (the plateau began up to a block before the trigger) */
        const int32_t expect = static_cast<int32_t>(t0) + 192 - 16;
        float lbest = 0.0f;
        int32_t lt = -1;
        for (int32_t t = expect - 24; t <= expect + 24; t++) {
            if (t < 0 || static_cast<size_t>(t) + 128 + 80 > kSnap) continue;
            const float v = ltf_corr(static_cast<size_t>(t)) + ltf_corr(static_cast<size_t>(t) + 64);
            if (v > lbest) {
                lbest = v;
                lt = t;
            }
        }
        if (lt < 0) { /* no LTF: counted with the STF failures (the analyses' cap counts both) */
            if (res_.stf_fail < 0xFFFF) res_.stf_fail++;
            return;
        }
        /* fine offset from the two copies (64 apart) */
        cpx cl;
        lagcorr(static_cast<size_t>(lt), 64, 64, &cl);
        w = -ms::fast_atan2(cl.im, cl.re) / 64.0f;
        res_.cfo_hz = static_cast<int16_t>(ms::iround(w * static_cast<float>(kSampleRate) / ms::kTwoPi));
        /* channel: the mean of the two LTF symbols' spectra over the known sequence */
        cpx* const a = wa_;
        cpx* const b = wb_;
        cpx* const h = wh_;
        spectrum(static_cast<size_t>(lt), w, a);
        spectrum(static_cast<size_t>(lt) + 64, w, b);
        for (int k = -26; k <= 26; k++) {
            const int i = (k + 64) & 63;
            const float l = static_cast<float>(ltf_f_[k + 26]);
            h[i] = l != 0.0f ? ms::cscale(ms::cadd(a[i], b[i]), 0.5f * l) : cpx{0.0f, 0.0f};
        }
        /* the SIGNAL symbol: its CP (16) after the second copy, then 64 */
        cpx* const y = wb_; /* b is in h now */
        spectrum(static_cast<size_t>(lt) + 128 + 16, w, y);
        /* pilots (symbol 0: +1 at -21, -7, 7; -1 at 21): the common phase */
        static constexpr int kPil[4] = {-21, -7, 7, 21};
        static constexpr float kPv[4] = {1.0f, 1.0f, 1.0f, -1.0f};
        cpx pc{0.0f, 0.0f};
        for (int i = 0; i < 4; i++) {
            const int k = (kPil[i] + 64) & 63;
            pc = ms::cadd(pc, ms::cscale(ms::cmulc(y[k], h[k]), kPv[i]));
        }
        const float pm = ms::cmag(pc);
        const cpx rot = pm > 0.0f ? cpx{pc.re / pm, -pc.im / pm} : cpx{1.0f, 0.0f};
        /* 48 soft bits in subcarrier order: Re(y h* rot) */
        float soft[48];
        for (int i = 0; i < 48; i++) {
            const int k = (data_sc(i) + 64) & 63;
            soft[i] = ms::cmul(ms::cmulc(y[k], h[k]), rot).re;
        }
        /* deinterleave (N_CBPS 48, BPSK): coded bit k went to position 3 (k mod 16) + k / 16 */
        float cb[48];
        for (int k = 0; k < 48; k++) cb[k] = soft[3 * (k % 16) + k / 16];
        uint32_t bits = 0;
        const int dist = viterbi(cb, bits);
        if (dist < 8 && res_.dist_hist[dist] < 0xFFFF) res_.dist_hist[dist]++;
        if (res_.sig_seen < 0xFFFF) res_.sig_seen++;
        /* bit i of the SIGNAL field is bit i of `bits` (bit 0 first in time) */
        const uint32_t rate = bits & 0xF; /* R1..R4, R1 in bit 0 */
        const bool reserved0 = !((bits >> 4) & 1);
        const uint32_t length = (bits >> 5) & 0xFFF;
        uint32_t par = 0;
        for (int i = 0; i <= 17; i++) par ^= (bits >> i) & 1;
        const bool tail0 = ((bits >> 18) & 0x3F) == 0;
        const int ri = rate_index(rate);
        if (ri >= 0 && reserved0 && par == 0 && tail0 && length >= 1 && dist <= 6) {
            if (res_.sig_ok < 0xFFFF) res_.sig_ok++;
            if (res_.rate_hist[ri] < 0xFFFF) res_.rate_hist[ri]++;
            res_.len_sum += length;
        } else {
            if (res_.sig_bad < 0xFFFF) res_.sig_bad++;
        }
    }

    /* the rate code (R1 first: bit 0) to 6, 9, 12, 18, 24, 36, 48, 54 Mb/s = 0..7, -1 not legal */
    static int rate_index(uint32_t r) {
        /* R1R2R3R4: 1101 6, 1111 9, 0101 12, 0111 18, 1001 24, 1011 36, 0001 48, 0011 54 */
        static constexpr uint8_t kCode[8] = {0b1011, 0b1111, 0b1010, 0b1110, 0b1001, 0b1101, 0b1000, 0b1100}; /* R4R3R2R1 as bits 3..0 */
        for (int i = 0; i < 8; i++)
            if (r == kCode[i]) return i;
        return -1;
    }

    /* |<x(t..t+63), the LTF>|^2 (normalised template). No offset removed: within the +-60 kHz an 802.11
     * channel may be off (+-25 ppm at 2.4 GHz), 64 samples turn by at most 1.2 rad: a timing search only. */
    float ltf_corr(size_t t) const {
        float re = 0.0f, im = 0.0f;
        for (size_t n = 0; n < 64; n++) {
            const cpx v = s(t + n);
            re += v.re * ltf_t_[n].re - v.im * ltf_t_[n].im;
            im += v.re * ltf_t_[n].im + v.im * ltf_t_[n].re;
        }
        return re * re + im * im;
    }
    /* e^{-j w t}: removes an offset of w rad a sample */
    static cpx rot_at(size_t t, float w) {
        const float a = w * static_cast<float>(t);
        return cpx{ms::fcos(a), -ms::fsin(a)};
    }
    /* the 64-point spectrum of the samples from t, the offset w (rad a sample) removed */
    void spectrum(size_t t, float w, cpx* out) const {
        const cpx step{ms::fcos(w), -ms::fsin(w)};
        cpx r = rot_at(t, w);
        for (size_t n = 0; n < 64; n++) {
            out[n] = ms::cmul(s(t + n), r);
            r = ms::cmul(r, step);
        }
        fft_.run(out, 64, false);
    }

    /* K = 7, g0 = 133, g1 = 171 (octal), 24 data bits from 48 soft bits (positive = 1), the end state free.
     * Returns the Hamming distance of the re-encoded bits to the hard decisions; bits in `out`. */
    static uint8_t enc_calc(uint32_t reg) { /* reg bit i = input i steps ago (bit 0 the current) */
        uint32_t a = reg & 0x6D, b = reg & 0x4F; /* 133: taps 0, 2, 3, 5, 6; 171: taps 0, 1, 2, 3, 6 */
        a ^= a >> 4;
        a ^= a >> 2;
        a ^= a >> 1;
        b ^= b >> 4;
        b ^= b >> 2;
        b ^= b >> 1;
        return static_cast<uint8_t>(((a & 1) << 1) | (b & 1));
    }
    uint8_t enc_out(uint32_t reg) const { return enc_[reg & 0x7F]; }
    int viterbi(const float* cb, uint32_t& out) {
        float* const pm = pm_;
        float* const nm = nm_;
        uint64_t* const dec = dec_; /* survivor bit per state */
        for (int i = 0; i < 64; i++) pm[i] = i == 0 ? 0.0f : -1e30f;
        /* state = the last 6 inputs, bit 0 the newest */
        for (int t = 0; t < 24; t++) {
            const float sa = cb[2 * t], sb = cb[2 * t + 1];
            uint64_t d = 0;
            for (int ns = 0; ns < 64; ns++) {
                const uint32_t in = ns & 1;
                float bm = -1e30f;
                int bp = 0;
                for (int old_msb = 0; old_msb < 2; old_msb++) {
                    const int ps = (ns >> 1) | (old_msb << 5);
                    const uint32_t reg = (static_cast<uint32_t>(ps) << 1) | in; /* bit 0 now, bits 1..6 the state */
                    const uint8_t o = enc_out(reg);
                    const float m = pm[ps] + ((o & 2) ? sa : -sa) + ((o & 1) ? sb : -sb);
                    if (m > bm) {
                        bm = m;
                        bp = old_msb;
                    }
                }
                nm[ns] = bm;
                if (bp) d |= (1ull << ns);
            }
            dec[t] = d;
            std::memcpy(pm, nm, sizeof(pm_));
        }
        /* trace back from the best end state (not forced to 0: the tail bits are then a check, not a given) */
        int st = 0;
        for (int i = 1; i < 64; i++)
            if (pm[i] > pm[st]) st = i;
        uint32_t bits = 0;
        for (int t = 23; t >= 0; t--) {
            bits |= static_cast<uint32_t>(st & 1) << t;
            const int old_msb = (dec[t] >> st) & 1;
            st = (st >> 1) | (old_msb << 5);
        }
        out = bits;
        /* re-encode and count the hard-decision differences */
        uint32_t reg = 0;
        int dist = 0;
        for (int t = 0; t < 24; t++) {
            reg = ((reg << 1) | ((bits >> t) & 1)) & 0x7F;
            const uint8_t o = enc_out(reg);
            dist += ((o >> 1) & 1) != (cb[2 * t] > 0.0f ? 1u : 0u);
            dist += (o & 1) != (cb[2 * t + 1] > 0.0f ? 1u : 0u);
        }
        return dist;
    }
    static void hist(uint16_t* h, float m) {
        const int i = m >= 0.9f ? 3 : (m >= 0.75f ? 2 : (m >= 0.5f ? 1 : 0));
        if (h[i] < 0xFFFF) h[i]++;
    }

    alignas(4) int8_t snap_[2 * kSnap];
    /* stage B's work (members, not the baseband thread's 4 KB stack) */
    cpx wa_[64], wb_[64], wh_[64];
    float pm_[64], nm_[64];
    uint64_t dec_[24];
    uint8_t enc_[128];
    cpx ltf_t_[64];
    float ltf_f_[53];
    ms::Fft<64> fft_{};
    uint32_t floors_[kFloorBufs]{};
    uint32_t floor_{0};
    size_t nfl_{0};
    size_t snap_n_{0};
    uint32_t park_{0};
    uint32_t total_{0};
    int quiet_{0};
    bool snapping_{false};
    bool pending_{false};
    bool ready_{false};
    Result res_{};
};

}  // namespace wofdm
}  // namespace sigdet

#endif /*__SIGDET_WOFDM_HPP__*/
