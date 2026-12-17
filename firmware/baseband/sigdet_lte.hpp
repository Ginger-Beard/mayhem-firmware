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

/* The LTE park's analyser (PSDO MODE_LTE; the result and the keys:
 * common/sigdet_lte_park.hpp). Header only, no ChibiOS: the host test runs it
 * as it is (firmware/test/baseband/sigdet_lte_test.cpp).
 *
 * While the park runs (every DMA buffer, in the baseband thread): the first
 * kCapture int8 IQ samples at 1.92 Msps are stored (10.33 ms: two PSS 5 ms
 * apart whatever the start; 39.7 KB); every sample of the park goes into key
 * A's slot fold P[n mod 960] += y[n] y*[n - 128] (int32, 7.7 KB) and the
 * power and DC sums, ~30 cycles a sample (the M4 has ~104 at 1.92 Msps).
 * Then the analysis, one piece per step() (one per DMA buffer, <~1.5 ms each,
 * so the event thread runs between them):
 *  - key A from the fold (prefix sums, the 960 alignments of the CP windows);
 *  - the log's lags 16.7 / 33.3 / 50 / 83.3 us on the stored capture, one a step;
 *  - pass 1, one 128-sample block a step: FFT256 of 256 samples, and for each
 *    root (3) and raster offset (7: -300..+300 kHz) the 128 bins around the
 *    offset times the template's spectrum, IFFT128: the PSS correlation at
 *    every second sample (0.96 Msps). Each hypothesis keeps the sum of |c|^2
 *    and its two highest peaks;
 *  - pass 2, one candidate a step (the kMaxCands highest peak / mean): the
 *    peak at the full rate with a fine frequency search (+-7.5 kHz in
 *    1.25 kHz), the window's FFT128 there and 5 ms away, the roots' phase
 *    patterns on the 62 subcarriers;
 *  - both keys: the refinement, one whole-subcarrier move a step (121): where
 *    the PSS really is when the one found is a Zadoff-Chu alias (refine()).
 * Memory ~62 KB (capture 39,680, fold 7,680, templates 12,288, work 3 KB).
 * Cycles (estimated; measured on the device in Result::cycles): pass 1
 * ~0.3 M a block, ~45 M in all; pass 2 ~0.2 M a candidate. */

#ifndef __SIGDET_LTE_HPP__
#define __SIGDET_LTE_HPP__

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_lte_park.hpp"
#include "sigdet_ms_dsp.hpp"

namespace sigdet {
namespace lte {

class Analyser {
   public:
    static constexpr size_t kBlock = 128;
    static constexpr size_t kBlocks = 155;
    static constexpr size_t kCapture = kBlock * kBlocks; /* 19,840 samples, 10.33 ms */
    static_assert(kCapture == kCaptureSamples, "the capture's size (sigdet_lte_park.hpp)");
    static constexpr size_t kHalfFrame = 9600;           /* 5 ms */
    static constexpr size_t kSlot = 960;                 /* 0.5 ms */
    static constexpr int kNumRaster = 2 * kRasterMax + 1;
    static constexpr int kRoots = 4;     /* 25, 29, 34, and 38: a mirrored 25 (a receiver whose spectrum is mirrored; never named) */
    static constexpr int kLteRoots = 3;
    static constexpr int kCfoSteps = 2;                 /* pass 1 also at +-15, +-30 kHz (whole subcarriers) */
    static constexpr int kNumCfo = 2 * kCfoSteps + 1;
    static constexpr int kHyps = kNumRaster * kNumCfo * kRoots;
    static constexpr int kMaxCands = 4;
    static constexpr float kPass1Min = 8.0f; /* a pass-1 peak / mean worth a pass 2 */
    static constexpr size_t kChunk = 2048;   /* the lag sums work in pieces of at most this (a DMA buffer) */
    static constexpr size_t kLagMax = 160;
    static_assert(kLags[kNumLags - 1] == kLagMax && kLags[kLagLte] == kBlock, "lags");

    Analyser() = default;
    Analyser(const Analyser&) = delete;
    Analyser& operator=(const Analyser&) = delete;

    /* A new park of park_samples (at least the capture); the templates are made on the first one (and again
     * after an NR search, which borrows one of them). nr: after the LTE keys, search the capture for an NR
     * (15 kHz SCS) SS block when key A holds. */
    static constexpr uint8_t kNr15 = 1;
    static constexpr uint8_t kNr30 = 2;
    void begin(uint32_t park_samples, uint8_t nr = 0) {
        if (!ready_) make_zc();
        nr_req_ = (nr & kNr15) != 0;
        n3_req_ = (nr & kNr30) != 0 && !nr_req_;
        park_ = park_samples < kCapture ? static_cast<uint32_t>(kCapture) : park_samples;
        total_ = 0;
        n_ = 0;
        sum_i_ = sum_q_ = 0;
        pow_ = 0;
        lag_n_ = 0;
        std::memset(fold_, 0, sizeof(fold_));
        phase_ = 0;
        stage_ = kStCapture;
        idx_ = 0;
        ncand_ = 0;
        cand_ = 0;
        best_pss1_ = -1.0f;
        best_p1_ = -1.0f;
        hcount_ = 0;
        fa_ = 0.0f;
        for (auto& h : hyp_) h = Hyp{};
        res_ = Result{};
    }

    /* n IQ pairs (int8, I first): the first kCapture are stored, every one of the park goes into the
     * lag sums and the fold; true once the park is complete. */
    bool feed(const int8_t* iq, size_t n) {
        if (stage_ != kStCapture) return true;
        while (n && total_ < park_) {
            size_t c = n > kChunk ? kChunk : n;
            if (c > park_ - total_) c = park_ - total_;
            if (n_ < kCapture) {
                const size_t s = c < kCapture - n_ ? c : kCapture - n_;
                std::memcpy(cap_ + 2 * n_, iq, 2 * s);
                n_ += s;
            }
            lags(iq, c);
            total_ += static_cast<uint32_t>(c);
            iq += 2 * c;
            n -= c;
        }
        if (total_ < park_) return false;
        stage_ = kStPrep;
        return true;
    }

    bool capturing() const { return stage_ == kStCapture; }
    bool done() const { return stage_ == kStDone; }
    const Result& result() const { return res_; }
    Result& result() { return res_; }
    /* the stored capture (int8 I, Q; bytes): unchanged until the next begin() + feed() */
    const int8_t* capture() const { return cap_; }
    size_t capture_bytes() const { return 2 * n_; }

    /* One piece of the analysis; true when the result is complete. */
    bool step() {
        switch (stage_) {
            case kStCapture:
                return false;
            case kStPrep:
                prep();
                stage_ = kStKeyA;
                return false;
            case kStKeyA:
                key_a();
                stage_ = kStTmpl;
                return false;
            case kStTmpl:
                make_tmpl();
                stage_ = kStLagLog;
                idx_ = 0;
                return false;
            case kStLagLog:
                if (static_cast<size_t>(idx_) != kLagLte) lag_stored(static_cast<size_t>(idx_));
                if (++idx_ >= static_cast<int>(kNumLags)) {
                    stage_ = kStPass1;
                    idx_ = 0;
                }
                return false;
            case kStPass1:
                pass1_block(static_cast<size_t>(idx_));
                if (++idx_ >= static_cast<int>(kBlocks - 1)) {
                    pick_candidates();
                    stage_ = ncand_ ? kStPass2 : lte_end();
                    cand_ = 0;
                }
                return stage_ == kStDone;
            case kStPass2:
                pass2(cand_);
                if (++cand_ >= ncand_) {
                    stage_ = (res_.key_b && res_.key_a) ? kStRefine : lte_end();
                    idx_ = -kAliasSc;
                    ref_best_ = -1.0f;
                }
                return stage_ == kStDone;
            case kStRefine:
                refine(idx_);
                if (++idx_ > kAliasSc) {
                    finish_refine();
                    stage_ = lte_end();
                }
                return stage_ == kStDone;
            case kStNrTmpl:
                nr_tmpl();
                stage_ = kStNrPass1;
                idx_ = 0;
                return false;
            case kStNrPass1:
                nr_pass1_block(static_cast<size_t>(idx_));
                if (++idx_ >= static_cast<int>(kBlocks - 1)) {
                    nr_pick();
                    stage_ = ncand_ ? kStNrPass2 : kStDone;
                    cand_ = 0;
                    nr_best_p1_ = -1.0f;
                    nr_best_pat_ = -1.0f;
                }
                return stage_ == kStDone;
            case kStNrPass2:
                nr_pass2(cand_);
                if (++cand_ >= ncand_) stage_ = kStDone;
                return stage_ == kStDone;
            case kStN3Fold:
                n3_fold();
                stage_ = kStN3Key;
                return false;
            case kStN3Key:
                n3_key_a();
                stage_ = kStN3Tmpl;
                return false;
            case kStN3Tmpl:
                n3_tmpl();
                stage_ = kStN3Pass1;
                idx_ = 0;
                return false;
            case kStN3Pass1:
                n3_pass1_block(static_cast<size_t>(idx_));
                if (++idx_ >= static_cast<int>(kBlocks - 1)) {
                    n3_pick();
                    stage_ = ncand_ ? kStN3Pass2 : kStDone;
                    cand_ = 0;
                    nr_best_p1_ = -1.0f;
                    nr_best_pat_ = -1.0f;
                }
                return stage_ == kStDone;
            case kStN3Pass2:
                n3_pass2(cand_);
                if (++cand_ >= ncand_) stage_ = kStDone;
                return stage_ == kStDone;
            case kStDone:
            default:
                return true;
        }
    }

   private:
    enum Stage : uint8_t { kStCapture,
                           kStPrep,
                           kStKeyA,
                           kStTmpl,
                           kStLagLog,
                           kStPass1,
                           kStPass2,
                           kStRefine,
                           kStNrTmpl,
                           kStNrPass1,
                           kStNrPass2,
                           kStN3Fold,
                           kStN3Key,
                           kStN3Tmpl,
                           kStN3Pass1,
                           kStN3Pass2,
                           kStDone };
    struct Peak {
        float v{0.0f};
        int32_t t{-1};
    };
    struct Hyp {
        float sum{0.0f};
        Peak top[2]{};
    };
    struct Cand {
        int8_t raster;
        int8_t cfo; /* whole subcarriers */
        uint8_t root;
        int32_t t;
        float pmr;
    };

    using cpx = ms::cpx;

    /* ---------------------------------------------------------- templates */
    /* the n with fa + 15 kHz n nearest raster x 100 kHz (the hypotheses keep key A's offset modulo 15 kHz) */
    int n_of(int raster) const { return ms::iround((100000.0f * static_cast<float>(raster) - fa_) / 15000.0f); }
    float hyp_f(int raster, int c) const { return fa_ + 15000.0f * static_cast<float>(n_of(raster) + c); }
    static int zc_root(int nid2) { return nid2 == 0 ? 25 : (nid2 == 1 ? 29 : (nid2 == 2 ? 34 : 38)); }
    /* subcarrier k (-31..-1, 1..31) of the PSS: index into zc_ (0..61) */
    static int zc_index(int k) { return k < 0 ? k + 31 : k + 30; }

    SIGDET_MS_COLD void make_zc() {
        for (int r = 0; r < kRoots; r++) {
            const int u = zc_root(r);
            /* the 62 subcarriers -31..-1, 1..31 into a 128-point spectrum */
            for (auto& z : work_) z = cpx{0.0f, 0.0f};
            for (int n = 0; n < 62; n++) {
                const int m = n < 31 ? n * (n + 1) : (n + 1) * (n + 2);
                const int idx = (u * m) % 126; /* exp(-j pi u m / 63) = exp(-j 2 pi idx / 126) */
                const float a = -ms::kTwoPi * static_cast<float>(idx) / 126.0f;
                zc_[r][n] = cpx{ms::fcos(a), ms::fsin(a)};
                const int k = n < 31 ? n - 31 : n - 30;
                work_[(k + 128) & 127] = zc_[r][n];
            }
            fft_.run(work_, 128, true); /* p[n] = sum X[k] e^{+j 2 pi k n / 128} */
            float e = 0.0f;
            for (size_t n = 0; n < kBlock; n++) e += ms::cmag2(work_[n]);
            const float g = 1.0f / std::sqrt(e);
            for (size_t n = 0; n < kBlock; n++) pss_[r][n] = ms::cscale(work_[n], g);
        }
        ready_ = true;
    }

    /* Pass 1's templates for this park, one per root: the spectrum of the zero-padded PSS turned by frac_, the
     * part of key A's offset (fa_, modulo one subcarrier) beyond whole 7.5 kHz bins: every hypothesis
     * F = fa_ + 15 kHz n is then a whole number of bins (b0_ + 2 n) from it. */
    SIGDET_MS_COLD void make_tmpl() {
        b0_ = ms::iround(fa_ / 7500.0f);
        frac_ = fa_ - 7500.0f * static_cast<float>(b0_);
        for (int r = 0; r < kRoots; r++) {
            {
                const float w = ms::kTwoPi * frac_ / static_cast<float>(kSampleRate);
                for (size_t n = 0; n < 256; n++) {
                    if (n < kBlock) {
                        const float a = w * static_cast<float>(n);
                        work_[n] = ms::cmul(pss_[r][n], cpx{ms::fcos(a), ms::fsin(a)});
                    } else {
                        work_[n] = cpx{0.0f, 0.0f};
                    }
                }
                fft_.run(work_, 256, false);
                for (int j = 0; j < 128; j++) {
                    const cpx p = work_[(j - 64 + 256) & 255];
                    tmpl_[r][j] = cpx{p.re, -p.im}; /* conj */
                }
            }
        }
    }

    /* ---------------------------------------------------------- the park's sums */
    cpx y(size_t n) const { return cpx{static_cast<float>(cap_[2 * n]) - dc_.re, static_cast<float>(cap_[2 * n + 1]) - dc_.im}; }

    /* Every sample of the park (real time, ~30 cycles a sample): the slot fold of the 66.7 us lag product
     * y[n] y*[n-128] (the last kBlock samples of the previous chunk are kept), and the sums for R(0) and the DC.
     * Integer per chunk (2048 x 2 x 128^2 < 2^31); a fold bin gets ~200 products a 100 ms park (int32 to ~10 s).
     * The log's other lags come from the stored capture after the park (lag_stored). */
    void lags(const int8_t* iq, size_t c) {
        constexpr size_t H = kBlock;
        std::memcpy(lin_ + 2 * H, iq, 2 * c);
        int32_t si = 0, sq = 0;
        uint32_t pw = 0;
        /* the park's first kBlock samples have no history yet */
        const size_t first = total_ >= H ? 0 : H - total_;
        uint32_t ph = phase_;
        int32_t* const fold = fold_;
        const int8_t* x = lin_ + 2 * H;
        const int8_t* d = lin_;
        for (size_t k = 0; k < c; k++) {
            const int32_t xi = x[2 * k], xq = x[2 * k + 1];
            si += xi;
            sq += xq;
            pw += static_cast<uint32_t>(xi * xi + xq * xq);
            if (k >= first) {
                const int32_t di = d[2 * k], dq = d[2 * k + 1];
                fold[2 * ph] += xi * di + xq * dq;
                fold[2 * ph + 1] += xq * di - xi * dq;
            }
            if (++ph == kSlot) ph = 0;
        }
        phase_ = ph;
        lag_n_ += c > first ? static_cast<uint32_t>(c - first) : 0;
        sum_i_ += si;
        sum_q_ += sq;
        pow_ += pw;
        /* keep the last H samples as the next chunk's history */
        std::memmove(lin_, lin_ + 2 * c, 2 * H);
    }

    /* |R(L)| / R(0) of the stored capture (the log's lags other than 128), one lag a step */
    void lag_stored(size_t li) {
        const size_t L = kLags[li];
        float re = 0.0f, im = 0.0f, e = 0.0f;
        for (size_t n = 0; n + L < kCapture; n++) {
            const cpx a = y(n + L), b = y(n);
            re += a.re * b.re + a.im * b.im;
            im += a.im * b.re - a.re * b.im;
            e += ms::cmag2(b);
        }
        res_.acf_milli[li] = milli(e > 0.0f ? std::sqrt(re * re + im * im) / e : 0.0f);
    }

    void prep() {
        /* the stored capture's own DC (the lags, pass 1 and 2) and its clipping */
        int32_t ci = 0, cq = 0;
        uint32_t clip = 0;
        for (size_t k = 0; k < kCapture; k++) {
            const int8_t a = cap_[2 * k], b = cap_[2 * k + 1];
            ci += a;
            cq += b;
            clip += (a >= 127 || a <= -127 || b >= 127 || b <= -127) ? 1u : 0u;
        }
        const float invc = 1.0f / static_cast<float>(kCapture);
        dc_ = cpx{static_cast<float>(ci) * invc, static_cast<float>(cq) * invc};
        /* the park's R(0) of the DC-free samples */
        const float inv = 1.0f / static_cast<float>(total_);
        pdc_ = cpx{static_cast<float>(sum_i_) * inv, static_cast<float>(sum_q_) * inv};
        r0_ = static_cast<float>(pow_) * inv - ms::cmag2(pdc_);
        if (r0_ < 1e-6f) r0_ = 1e-6f;
        res_.samples = total_;
        res_.clip = static_cast<uint16_t>(clip > 0xFFFF ? 0xFFFF : clip);
        const float lvl = static_cast<float>(pow_) * inv / (127.0f * 127.0f);
        res_.level_cdb = static_cast<int16_t>(ms::iround(100.0f * ms::db10(lvl > 1e-9f ? lvl : 1e-9f)));
    }

    /* ---------------------------------------------------------- key A */
    /* The LTE slot at 1.92 Msps: symbol l starts at kSym[l] (CP 10, then 9 x 6; 138 + 6 x 137 = 960). The lag
     * product y[n] y*[n-128] holds the CP correlation for n in [start + 128, start + 128 + cp). */
    static constexpr uint16_t kSymStart[7] = {0, 138, 275, 412, 549, 686, 823};
    static constexpr uint8_t kSymCp[7] = {10, 9, 9, 9, 9, 9, 9};
    static constexpr uint32_t kCpPerSlot = 64;

    /* sum of the fold (prefix sums in pre) over [a, a + len), circular */
    cpx win(const float*, uint32_t a, uint32_t len) const {
        a %= kSlot;
        const uint32_t e = a + len; /* exclusive */
        auto at = [&](uint32_t i) {
            cpx v{0.0f, 0.0f};
            if (i) {
                std::memcpy(&v.re, &fold_[2 * (i - 1)], sizeof(float));
                std::memcpy(&v.im, &fold_[2 * (i - 1) + 1], sizeof(float));
            }
            return v;
        };
        if (e <= kSlot) return ms::csub(at(e), at(a));
        return ms::cadd(ms::csub(at(kSlot), at(a)), at(e - kSlot));
    }

    void key_a() {
        /* the fold to float prefix sums, in place (memcpy: no aliasing of int32 as float); the DC's share
         * (|dc|^2 a product) off first */
        float* pre = reinterpret_cast<float*>(fold_);
        static_assert(sizeof(float) == sizeof(int32_t), "in place");
        const uint32_t per_bin = lag_n_ / kSlot;
        const float dc2 = ms::cmag2(pdc_);
        float re = 0.0f, im = 0.0f;
        for (size_t i = 0; i < kSlot; i++) {
            re += static_cast<float>(fold_[2 * i]) - dc2 * static_cast<float>(per_bin);
            im += static_cast<float>(fold_[2 * i + 1]);
            std::memcpy(&fold_[2 * i], &re, sizeof(float));
            std::memcpy(&fold_[2 * i + 1], &im, sizeof(float));
        }
        /* the whole fold is R(128) of the park (the log's 66.7 us lag) */
        res_.acf_milli[kLagLte] = milli(lag_n_ ? std::sqrt(re * re + im * im) / (r0_ * static_cast<float>(lag_n_)) : 0.0f);
        float best = 0.0f, sum = 0.0f;
        uint32_t at = 0;
        for (uint32_t p0 = 0; p0 < kSlot; p0++) {
            cpx m{0.0f, 0.0f};
            for (int l = 0; l < 7; l++) m = ms::cadd(m, win(pre, p0 + kSymStart[l] + kBlock, kSymCp[l]));
            const float a = ms::cmag(m);
            sum += a;
            if (a > best) {
                best = a;
                at = p0;
            }
        }
        /* the symbols at the best alignment: one burst (a pulse a little longer than 66.7 us) fills one window */
        float wmax = 0.0f, w[7];
        for (int l = 0; l < 7; l++) {
            w[l] = ms::cmag(win(pre, at + kSymStart[l] + kBlock, kSymCp[l]));
            if (w[l] > wmax) wmax = w[l];
        }
        uint8_t nwin = 0;
        for (int l = 0; l < 7; l++) nwin += (w[l] >= 0.25f * wmax && wmax > 0.0f) ? 1 : 0;
        const float norm = r0_ * static_cast<float>(kCpPerSlot) * static_cast<float>(per_bin ? per_bin : 1);
        const float score = best / norm;
        const float mean = sum / static_cast<float>(kSlot);
        res_.cp_milli = milli(score);
        res_.cp_pk_x10 = x10(mean > 0.0f ? best / mean : 0.0f);
        res_.cp_win = nwin;
        res_.key_a = (res_.cp_milli >= kCpMinMilli && res_.cp_pk_x10 >= kCpPeakX10 && nwin >= kCpMinWin) ? 1 : 0;
        /* the frequency offset modulo one subcarrier: the CP product's phase is 2 pi f Tu (Tu = 1/15 kHz); used
         * when the fold has CP structure at all, else 0 */
        fa_ = 0.0f;
        if (res_.cp_pk_x10 >= kCpPeakX10) {
            cpx m{0.0f, 0.0f};
            for (int l = 0; l < 7; l++) m = ms::cadd(m, win(pre, at + kSymStart[l] + kBlock, kSymCp[l]));
            fa_ = ms::fast_atan2(m.im, m.re) / ms::kTwoPi * 15000.0f;
        }
        res_.cfo_a_hz = static_cast<int16_t>(ms::iround(fa_));
        slot_at_ = at;
    }

    /* ---------------------------------------------------------- pass 1 */
    static void add_peak(Hyp& h, float v, int32_t t) {
        /* the two highest, at least 2 symbols apart (one per PSS) */
        if (h.top[0].t >= 0 && (t - h.top[0].t < 256 && h.top[0].t - t < 256)) {
            if (v > h.top[0].v) h.top[0] = Peak{v, t};
            return;
        }
        if (h.top[1].t >= 0 && (t - h.top[1].t < 256 && h.top[1].t - t < 256)) {
            if (v > h.top[1].v) h.top[1] = Peak{v, t};
        } else if (v > h.top[1].v) {
            h.top[1] = Peak{v, t};
        } else {
            return;
        }
        if (h.top[1].v > h.top[0].v) {
            const Peak p = h.top[0];
            h.top[0] = h.top[1];
            h.top[1] = p;
        }
    }

    void pass1_block(size_t b) {
        const size_t t0 = b * kBlock;
        for (size_t n = 0; n < 256; n++) work_[n] = y(t0 + n);
        fft_.run(work_, 256, false);
        hcount_ += 64;
        for (int k = -kRasterMax; k <= kRasterMax; k++) {
            for (int c = -kCfoSteps; c <= kCfoSteps; c++) {
            /* F = fa + 15 kHz n near k x 100 kHz: n of the one within +-7.5 kHz of it, plus c */
            const int n = n_of(k) + c;
            const int m = b0_ + 2 * n; /* 15 kHz = two 7.5 kHz bins */
            for (int r = 0; r < kRoots; r++) {
                const cpx* T = tmpl_[r];
                for (int j = 0; j < 128; j++) prod_[j] = ms::cmul(work_[(m + j - 64 + 512) & 255], T[j]);
                fft_.run(prod_, 128, true);
                Hyp& h = hyp_[((k + kRasterMax) * kNumCfo + (c + kCfoSteps)) * kRoots + r];
                float s = 0.0f, best = 0.0f;
                int bi = 0;
                for (int i = 0; i < 64; i++) {
                    const float v = ms::cmag2(prod_[i]);
                    s += v;
                    if (v > best) {
                        best = v;
                        bi = i;
                    }
                }
                h.sum += s;
                add_peak(h, best, static_cast<int32_t>(t0 + 2 * static_cast<size_t>(bi)));
            }
            }
        }
    }

    void pick_candidates() {
        ncand_ = 0;
        for (int hi = 0; hi < kHyps; hi++) {
            const Hyp& h = hyp_[hi];
            if (!hcount_ || h.sum <= 0.0f) continue;
            const float mean = h.sum / static_cast<float>(hcount_);
            for (const Peak& p : h.top) {
                if (p.t < 0) continue;
                const float pmr = p.v / mean;
                if (pmr < kPass1Min) continue;
                const int hk = hi / kRoots;
                const Cand c{static_cast<int8_t>(hk / kNumCfo - kRasterMax), static_cast<int8_t>(hk % kNumCfo - kCfoSteps), static_cast<uint8_t>(hi % kRoots), p.t, pmr};
                /* in order, the kMaxCands highest */
                int at = ncand_;
                while (at > 0 && cands_[at - 1].pmr < pmr) at--;
                if (at >= kMaxCands) continue;
                for (int j = (ncand_ < kMaxCands ? ncand_ : kMaxCands - 1); j > at; j--) cands_[j] = cands_[j - 1];
                cands_[at] = c;
                if (ncand_ < kMaxCands) ncand_++;
            }
        }
        res_.cands = static_cast<uint8_t>(ncand_);
    }

    /* ---------------------------------------------------------- pass 2 */
    /* q[n] = conj(pss[n]) e^{-j 2 pi f n / fs} */
    void make_q(int root, float f_hz, cpx* q) const {
        const float w = -ms::kTwoPi * f_hz / static_cast<float>(kSampleRate);
        const cpx step{ms::fcos(w), ms::fsin(w)};
        cpx rot{1.0f, 0.0f};
        for (size_t n = 0; n < kBlock; n++) {
            const cpx p = pss_[root][n];
            q[n] = ms::cmul(cpx{p.re, -p.im}, rot);
            rot = ms::cmul(rot, step);
        }
    }
    bool inside(int32_t t) const { return t >= 0 && static_cast<size_t>(t) + kBlock <= kCapture; }
    float corr2(int32_t t, const cpx* q) const {
        if (!inside(t)) return 0.0f;
        float re = 0.0f, im = 0.0f;
        const size_t t0 = static_cast<size_t>(t);
        for (size_t n = 0; n < kBlock; n++) {
            const cpx a = y(t0 + n);
            re += a.re * q[n].re - a.im * q[n].im;
            im += a.re * q[n].im + a.im * q[n].re;
        }
        return re * re + im * im;
    }
    float best_near(int32_t t, int span, const cpx* q, int32_t* at) const {
        float best = -1.0f;
        for (int d = -span; d <= span; d++) {
            const float v = corr2(t + d, q);
            if (v > best) {
                best = v;
                if (at) *at = t + d;
            }
        }
        return best;
    }
    /* The window at t brought to 0 Hz (f) and to its 128 subcarriers (work_). */
    void window_spectrum(int32_t t, float f_hz) {
        const float w = -ms::kTwoPi * f_hz / static_cast<float>(kSampleRate);
        const cpx step{ms::fcos(w), ms::fsin(w)};
        cpx rot{1.0f, 0.0f};
        for (size_t n = 0; n < kBlock; n++) {
            work_[n] = inside(t) ? ms::cmul(y(static_cast<size_t>(t) + n), rot) : cpx{0.0f, 0.0f};
            rot = ms::cmul(rot, step);
        }
        fft_.run(work_, 128, false);
    }
    /* The root's phase pattern in work_'s 62 PSS subcarriers: differential (sum Z_k Z*_{k+1} over the 60
     * neighbour pairs over their energy; 1 for the root's PSS whatever the timing within the window, the
     * load or a channel flat over a subcarrier), coherent (|sum Z_k|^2 / (62 sum |Z_k|^2)) and the spread of
     * the energy ((sum |Z|^2)^2 / (62 sum |Z|^4): 1 flat, 1/62 one subcarrier; a narrow signal's few bins
     * can line up in the differential by chance, a PSS fills the 62). */
    void pattern(int root, float& diff, float& coh, float& flat) const {
        cpx z[62];
        float e = 0.0f, e2 = 0.0f;
        cpx s{0.0f, 0.0f};
        for (int i = 0; i < 62; i++) {
            const int k = i < 31 ? i - 31 : i - 30;
            z[i] = ms::cmulc(work_[(k + 128) & 127], zc_[root][i]);
            const float m = ms::cmag2(z[i]);
            e += m;
            e2 += m * m;
            s = ms::cadd(s, z[i]);
        }
        flat = e2 > 0.0f ? e * e / (62.0f * e2) : 0.0f;
        cpx d{0.0f, 0.0f};
        float de = 0.0f;
        for (int i = 0; i + 1 < 62; i++) {
            if (i == 30) continue; /* -1 and +1 are not neighbours (DC between) */
            d = ms::cadd(d, ms::cmulc(z[i], z[i + 1]));
            de += 0.5f * (ms::cmag2(z[i]) + ms::cmag2(z[i + 1]));
        }
        diff = de > 0.0f ? ms::cmag(d) / de : 0.0f;
        coh = e > 0.0f ? ms::cmag2(s) / (62.0f * e) : 0.0f;
    }

    void pass2(int ci) {
        const Cand& c = cands_[ci];
        const float f0 = static_cast<float>(c.raster) * 100000.0f;
        const float fc = hyp_f(c.raster, c.cfo); /* the hypothesis' frequency */
        /* the fine frequency and the peak at the full rate */
        float p1 = -1.0f, fbest = fc;
        int32_t t1 = c.t;
        for (int s = -6; s <= 6; s++) {
            const float f = fc + 1250.0f * static_cast<float>(s);
            make_q(c.root, f, q_);
            int32_t at = c.t;
            const float v = best_near(c.t, 3, q_, &at);
            if (v > p1) {
                p1 = v;
                fbest = f;
                t1 = at;
            }
        }
        /* the patterns at the peak: this root and the other two */
        float d1 = 0.0f, coh = 0.0f, f1 = 0.0f, other = 0.0f;
        window_spectrum(t1, fbest);
        for (int r = 0; r < kRoots; r++) {
            if (r != c.root && r >= kLteRoots) continue; /* the mirror root is not an "other" root */
            float d, h, fl;
            pattern(r, d, h, fl);
            if (r == c.root) {
                d1 = d;
                coh = h;
                f1 = fl;
            } else if (d > other) {
                other = d;
            }
        }
        /* the same root 5 ms away (whichever side is inside the capture) */
        const int32_t t2c = inside(t1 + static_cast<int32_t>(kHalfFrame) + 3) ? t1 + static_cast<int32_t>(kHalfFrame) : t1 - static_cast<int32_t>(kHalfFrame);
        make_q(c.root, fbest, q_);
        int32_t t2 = t2c;
        best_near(t2c, 3, q_, &t2);
        float d2 = 0.0f, coh2 = 0.0f, f2 = 0.0f;
        window_spectrum(t2, fbest);
        pattern(c.root, d2, coh2, f2);

        const uint16_t a1 = milli(d1), a2 = milli(d2), ao = milli(other), ac = milli(coh), af = milli(f1 < f2 ? f1 : f2);
        const bool pass = a1 >= kPss1Milli && a2 >= kPss2Milli && 10u * a1 >= kOtherX10 * static_cast<uint32_t>(ao) && af >= kFlatMilli;
        /* Every candidate is checked; reported: of those that pass, the one with the highest correlation peak
         * (a Zadoff-Chu sequence shifted by whole subcarriers matches a time-shifted copy of itself: a
         * hypothesis 13 subcarriers off can pass the pattern test on 49 of the 62, but its peak is lower);
         * none passing, the one with the best pattern. */
        if (pass) {
            if (res_.key_b && p1 <= best_p1_) return;
            best_p1_ = p1;
        } else {
            if (res_.key_b || d1 <= best_pss1_) return;
            best_pss1_ = d1;
        }
        res_.root = c.root;
        res_.raster = c.raster;
        res_.cfo_10hz = static_cast<int16_t>(ms::iround((fbest - f0) / 10.0f));
        win_f_ = fbest;
        win_t_ = t1;
        res_.pmr1_x10 = x10(c.pmr);
        res_.pss1_milli = a1;
        res_.pss2_milli = a2;
        res_.other_milli = ao;
        res_.coh_milli = ac;
        res_.flat_milli = af;
        res_.key_b = pass ? 1 : 0;
    }
    /* A Zadoff-Chu sequence moved by whole subcarriers matches a time-moved copy of itself, so the pattern
     * test can pass at a hypothesis some subcarriers off the carrier's centre. The PSS's sequence (length 63,
     * root u) moved by d subcarriers matches it moved in time by m / 63 of a symbol, m = u d mod 63 (|m| <
     * 32): where m is small the window stays inside the cyclic prefix and the alias passes on the 62 - |d|
     * subcarriers that still overlap. The pattern test is normalised by the window's own energy, so the
     * subcarriers that do not overlap (the PSS's guard, an idle cell's empty ones) barely count: with the
     * carrier's own PSS outside the park's search, an alias with ~10 subcarriers in common is found and
     * named by two parks (host: roots 29 / 34 at d = +-37 (m = -+2, 45 kHz off the raster) and +-50, root 25
     * at d = +-33, +-40, +-47, +-53; d = +-13 and +-20 lie within a park's search of the carrier).
     * Where the PSS is: of the whole-subcarrier moves of the passing peak's frequency (+-kAliasSc: every d with
     * any overlap, the moved centre inside +-kAliasEdgeHz), the one with the highest correlation at a window
     * start within +-70 samples that lies on key A's symbol grid (an alias is the sequence moved in time: its
     * window is off the real symbols; the carrier's own PSS, even partly outside the passband, holds every
     * subcarrier the alias holds, at the right time). One move a step; the root is unchanged; only when key A
     * holds. A park confirming a candidate is centred within 50 kHz of it: a carrier up to 60 subcarriers
     * (900 kHz) away is in reach. */
    static constexpr int kAliasSc = 60;                 /* +-900 kHz */
    static constexpr float kAliasEdgeHz = 950000.0f;    /* a move beyond the 960 kHz Nyquist is another one 1.92 MHz away */
    static constexpr int kRefRasterMax = 10;            /* the refined centre: the park's +-10 x 100 kHz */
    static_assert(kAliasEdgeHz < 0.5f * kSampleRate, "the moves stay inside the capture's band");
    /* A window start on key A's symbol grid: the useful part of one of the slot's seven symbols (+-2). */
    bool on_grid(int32_t t) const {
        for (int l = 0; l < 7; l++) {
            const int32_t g = static_cast<int32_t>((slot_at_ + kSymStart[l] + kSymCp[l]) % kSlot);
            int32_t dd = (t - g) % static_cast<int32_t>(kSlot);
            if (dd < 0) dd += kSlot;
            if (dd <= 2 || dd >= static_cast<int32_t>(kSlot) - 2) return true;
        }
        return false;
    }
    void refine(int d) {
        const float f = win_f_ + 15000.0f * static_cast<float>(d);
        ref_v_[d + kAliasSc] = -1.0f;
        if (f > kAliasEdgeHz || f < -kAliasEdgeHz) return;
        make_q(res_.root, f, q_);
        for (int32_t t = win_t_ - 70; t <= win_t_ + 70; t++) {
            if (!on_grid(t)) continue; /* an alias's window is off the real symbol (key A holds: the grid is real) */
            const float v = corr2(t, q_);
            if (v > ref_v_[d + kAliasSc]) ref_v_[d + kAliasSc] = v;
            if (v > ref_best_) {
                ref_best_ = v;
                ref_f_ = f;
            }
        }
    }
    /* An LTE carrier's centre is on the 100 kHz raster (to within the receiver's error, far under 7.5 kHz): the
     * place is the move with the highest correlation among those within 7.5 kHz of a raster point that reach
     * half the best move's. An alias 37 subcarriers off (45 kHz from a raster point, seen on the air) is never
     * on it; none on it: the best move, as before (is_lte then names nothing). A move of 7 or 13 subcarriers
     * lands 5 kHz from a raster point, one of 20 or 40 on one: as before, the correlation decides. */
    void finish_refine() {
        if (ref_best_ <= 0.0f) return;
        float pick_v = 0.5f * ref_best_;
        for (int i = 0; i <= 2 * kAliasSc; i++) {
            if (ref_v_[i] < pick_v) continue;
            const float f = win_f_ + 15000.0f * static_cast<float>(i - kAliasSc);
            float e = f - 100000.0f * static_cast<float>(ms::iround(f / 100000.0f));
            if (e < 0.0f) e = -e;
            if (e > 7500.0f) continue;
            pick_v = ref_v_[i];
            ref_f_ = f;
        }
        /* the raster centre nearest the PSS (|offset| < 50 kHz: the receiver's error is far less) */
        const int k = ms::iround(ref_f_ / 100000.0f);
        res_.raster = static_cast<int8_t>(k < -kRefRasterMax ? -kRefRasterMax : (k > kRefRasterMax ? kRefRasterMax : k));
        res_.cfo_10hz = static_cast<int16_t>(ms::iround((ref_f_ - 100000.0f * static_cast<float>(res_.raster)) / 10.0f));
    }


    /* ---------------------------------------------------------- NR, 15 kHz SCS
     * An NR SS block (38.211 7.4.3): the PSS on subcarriers 56..182 of its 240, i.e. -64..+62 around SS_REF
     * (subcarrier 120, 38.104 5.4.3), a length-127 BPSK m-sequence, the three N_ID_2 its cyclic shifts by 43;
     * the SSS (BPSK, the product of two m-sequences) on the same subcarriers two symbols later. Below 3 GHz the
     * sync raster is N x 1200 kHz + 50 / 150 / 250 kHz: every SS_REF is 50 kHz off the 100 kHz raster the parks
     * sit on. The search, after the LTE keys and only when key A holds (NR 15 kHz has LTE's slot timing):
     *  - pass 1 as LTE's, on the borrowed sums: SS_REF at centre + 100 kHz j + 50 kHz (j -3..2), each +-2 whole
     *    subcarriers (the raster check: a PSS is only found at 0), 3 roots, the central +-32 subcarriers;
     *  - pass 2 (the kMaxCands best): fine frequency and timing on the subcarriers inside the passband, the
     *    roots' differential patterns there, and the symbol two later equalised by this one (Y' conj(H)): an SSS
     *    is BPSK there, fills the subcarriers (a sparse data symbol's few QPSK values can look BPSK), and is not
     *    the PSS again.
     * An m-sequence moved by whole subcarriers does not match itself; a root moved by 43 subcarriers (645 kHz)
     * matches another root, 45 kHz off the raster: not searched, and never at offset 0. Kept: the root. */
    static constexpr int kNrRasLo = -3;
    static constexpr int kNrNumRas = 6; /* SS_REF -250..+250 kHz: a scan 600 kHz apart covers every raster point */
    static constexpr int kNrSc = 2;
    static constexpr int kNrNumSc = 2 * kNrSc + 1;
    static constexpr int kNrRoots = 3;
    static constexpr int kNrHyps = kNrNumRas * kNrNumSc * kNrRoots;
    static_assert(kNrHyps <= kHyps, "the NR pass borrows the LTE pass-1 sums");
    static_assert(kNrRoots < kRoots, "the NR pass 2 template borrows the last LTE root's");
    static constexpr float kNrEdgeHz = 720000.0f; /* the passband used (the gateware's chain is flat to +-0.77 MHz) */
    static constexpr int32_t kNrSssLag = 274;     /* two symbols of 128 + 9 (no long CP inside an SS block) */

    /* the PSS of N_ID_2 r at index n (0..126): 1 - 2 x((n + 43 r) mod 127) */
    float nr_d(int r, int n) const {
        int m = n + 43 * r;
        if (m >= 127) m -= 127;
        if (m >= 127) m -= 127;
        return nrx_[m] ? -1.0f : 1.0f;
    }
    int nr_n_of(int j) const { return ms::iround((100000.0f * static_cast<float>(j) + 50000.0f - fa_) / 15000.0f); }
    float nr_f(int j, int c) const { return fa_ + 15000.0f * static_cast<float>(nr_n_of(j) + c); }

    SIGDET_MS_COLD void nr_tmpl() {
        /* the m-sequence x(i + 7) = x(i + 4) + x(i) mod 2, x(0..6) = 0 1 1 0 1 1 1 */
        static constexpr uint8_t x0[7] = {0, 1, 1, 0, 1, 1, 1};
        for (int i = 0; i < 7; i++) nrx_[i] = x0[i];
        for (int i = 0; i + 7 < 127; i++) nrx_[i + 7] = static_cast<uint8_t>((nrx_[i + 4] + nrx_[i]) & 1);
        ready_ = false; /* pss_[kRoots - 1] is borrowed in pass 2: the next park makes the LTE templates again */
        const float w = ms::kTwoPi * frac_ / static_cast<float>(kSampleRate);
        for (int r = 0; r < kNrRoots; r++) {
            /* the PSS at SS_REF = 0 Hz (subcarrier n - 64), unit energy, turned by frac_ as LTE's */
            for (auto& z : work_) z = cpx{0.0f, 0.0f};
            for (int n = 0; n < 127; n++) work_[(n - 64 + 128) & 127] = cpx{nr_d(r, n), 0.0f};
            fft_.run(work_, 128, true);
            const float g = 1.0f / std::sqrt(127.0f * 128.0f);
            for (size_t n = 0; n < kBlock; n++) {
                const float a = w * static_cast<float>(n);
                work_[n] = ms::cmul(ms::cscale(work_[n], g), cpx{ms::fcos(a), ms::fsin(a)});
            }
            fft_.run(work_, 256, false);
            for (int j = 0; j < 128; j++) {
                const cpx p = work_[(j - 64 + 256) & 255];
                tmpl_[r][j] = cpx{p.re, -p.im};
            }
        }
        for (auto& h : hyp_) h = Hyp{};
        res_.nr_done = 1;
        res_.nr_scs = 15;
    }

    void nr_pass1_block(size_t b) {
        const size_t t0 = b * kBlock;
        for (size_t n = 0; n < 256; n++) work_[n] = y(t0 + n);
        fft_.run(work_, 256, false);
        for (int jj = 0; jj < kNrNumRas; jj++) {
            const int n0 = nr_n_of(jj + kNrRasLo);
            for (int c = -kNrSc; c <= kNrSc; c++) {
                const int m = b0_ + 2 * (n0 + c);
                for (int r = 0; r < kNrRoots; r++) {
                    const cpx* T = tmpl_[r];
                    for (int j = 0; j < 128; j++) prod_[j] = ms::cmul(work_[(m + j - 64 + 512) & 255], T[j]);
                    fft_.run(prod_, 128, true);
                    Hyp& h = hyp_[(jj * kNrNumSc + (c + kNrSc)) * kNrRoots + r];
                    float s = 0.0f, best = 0.0f;
                    int bi = 0;
                    for (int i = 0; i < 64; i++) {
                        const float v = ms::cmag2(prod_[i]);
                        s += v;
                        if (v > best) {
                            best = v;
                            bi = i;
                        }
                    }
                    h.sum += s;
                    add_peak(h, best, static_cast<int32_t>(t0 + 2 * static_cast<size_t>(bi)));
                }
            }
        }
    }

    void nr_pick() {
        ncand_ = 0;
        for (int hi = 0; hi < kNrHyps; hi++) {
            const Hyp& h = hyp_[hi];
            if (!hcount_ || h.sum <= 0.0f) continue;
            const float mean = h.sum / static_cast<float>(hcount_);
            for (const Peak& p : h.top) {
                if (p.t < 0) continue;
                const float pmr = p.v / mean;
                if (pmr < kPass1Min) continue;
                const int hk = hi / kNrRoots;
                const Cand c{static_cast<int8_t>(hk / kNrNumSc + kNrRasLo), static_cast<int8_t>(hk % kNrNumSc - kNrSc), static_cast<uint8_t>(hi % kNrRoots), p.t, pmr};
                int at = ncand_;
                while (at > 0 && cands_[at - 1].pmr < pmr) at--;
                if (at >= kMaxCands) continue;
                for (int j = (ncand_ < kMaxCands ? ncand_ : kMaxCands - 1); j > at; j--) cands_[j] = cands_[j - 1];
                cands_[at] = c;
                if (ncand_ < kMaxCands) ncand_++;
            }
        }
        res_.nr_cands = static_cast<uint8_t>(ncand_);
    }

    /* q[n] = conj(p[n]) e^{-j 2 pi f n / fs} of a borrowed template p */
    void make_q_from(const cpx* p, float f_hz, cpx* q) const {
        const float w = -ms::kTwoPi * f_hz / static_cast<float>(kSampleRate);
        const cpx step{ms::fcos(w), ms::fsin(w)};
        cpx rot{1.0f, 0.0f};
        for (size_t n = 0; n < kBlock; n++) {
            q[n] = ms::cmul(cpx{p[n].re, -p[n].im}, rot);
            rot = ms::cmul(rot, step);
        }
    }

    /* Root r's differential pattern, coherence-free, on work_'s subcarriers n_lo..n_hi of the PSS (bin n - 64) */
    void nr_pattern(int r, int n_lo, int n_hi, float& diff, float& flat) const {
        float e = 0.0f, e2 = 0.0f, de = 0.0f;
        cpx d{0.0f, 0.0f}, prev{0.0f, 0.0f};
        for (int n = n_lo; n <= n_hi; n++) {
            const cpx z = ms::cscale(work_[(n - 64 + 128) & 127], nr_d(r, n));
            const float m = ms::cmag2(z);
            e += m;
            e2 += m * m;
            if (n > n_lo) {
                d = ms::cadd(d, ms::cmulc(prev, z));
                de += 0.5f * (ms::cmag2(prev) + m);
            }
            prev = z;
        }
        const float k = static_cast<float>(n_hi - n_lo + 1);
        flat = e2 > 0.0f ? e * e / (k * e2) : 0.0f;
        diff = de > 0.0f ? ms::cmag(d) / de : 0.0f;
    }

    void nr_pass2(int ci) {
        const Cand& c = cands_[ci];
        const float fr = 100000.0f * static_cast<float>(c.raster) + 50000.0f; /* the raster point */
        const float fc = nr_f(c.raster, c.cfo);
        /* the PSS subcarriers inside the passband */
        int n_lo = 127, n_hi = -1;
        for (int n = 0; n < 127; n++) {
            const float f = fc + 15000.0f * static_cast<float>(n - 64);
            if (f >= -kNrEdgeHz && f <= kNrEdgeHz) {
                if (n < n_lo) n_lo = n;
                n_hi = n;
            }
        }
        const int vis = n_hi >= n_lo ? n_hi - n_lo + 1 : 0;
        if (vis < 2) return;
        /* this root's template on those subcarriers (unit energy), in the borrowed pss_[kRoots - 1] */
        cpx* p = pss_[kRoots - 1];
        for (auto& z : work_) z = cpx{0.0f, 0.0f};
        for (int n = n_lo; n <= n_hi; n++) work_[(n - 64 + 128) & 127] = cpx{nr_d(c.root, n), 0.0f};
        fft_.run(work_, 128, true);
        const float g = 1.0f / std::sqrt(static_cast<float>(vis) * 128.0f);
        for (size_t n = 0; n < kBlock; n++) p[n] = ms::cscale(work_[n], g);
        /* the fine frequency and the peak at the full rate */
        float p1 = -1.0f, fbest = fc;
        int32_t t1 = c.t;
        for (int s = -6; s <= 6; s++) {
            const float f = fc + 1250.0f * static_cast<float>(s);
            make_q_from(p, f, q_);
            int32_t at = c.t;
            const float v = best_near(c.t, 3, q_, &at);
            if (v > p1) {
                p1 = v;
                fbest = f;
                t1 = at;
            }
        }
        /* the patterns at the peak: this root and the other two */
        window_spectrum(t1, fbest);
        float d1 = 0.0f, f1 = 0.0f, other = 0.0f;
        for (int r = 0; r < kNrRoots; r++) {
            float d, fl;
            nr_pattern(r, n_lo, n_hi, d, fl);
            if (r == c.root) {
                d1 = d;
                f1 = fl;
            } else if (d > other) {
                other = d;
            }
        }
        /* the SSS: the symbol two later, equalised by this one (H = Y d), must be BPSK (|sum W^2| / sum |W|^2
         * near 1; QPSK / QAM data or an empty symbol are not) and not the PSS again (|sum W d| / sum |W|) */
        float sss = 0.0f, rep = 1.0f, sflat = 0.0f;
        if (inside(t1 + kNrSssLag)) {
            for (int n = n_lo; n <= n_hi; n++) prod_[n] = ms::cscale(work_[(n - 64 + 128) & 127], nr_d(c.root, n)); /* H */
            window_spectrum(t1 + kNrSssLag, fbest);
            cpx s2{0.0f, 0.0f}, sd{0.0f, 0.0f};
            float e2 = 0.0f, e1 = 0.0f, ye = 0.0f, ye2 = 0.0f;
            for (int n = n_lo; n <= n_hi; n++) {
                const cpx yv = work_[(n - 64 + 128) & 127];
                const float m = ms::cmag2(yv);
                ye += m;
                ye2 += m * m;
                const cpx w = ms::cmulc(yv, prod_[n]); /* Y' conj(H) */
                s2 = ms::cadd(s2, ms::cmul(w, w));
                e2 += ms::cmag2(w);
                sd = ms::cadd(sd, ms::cscale(w, nr_d(c.root, n)));
                e1 += ms::cmag(w);
            }
            sss = e2 > 0.0f ? ms::cmag(s2) / e2 : 0.0f;
            rep = e1 > 0.0f ? ms::cmag(sd) / e1 : 1.0f;
            sflat = ye2 > 0.0f ? ye * ye / (static_cast<float>(vis) * ye2) : 0.0f;
        }
        const uint16_t a1 = milli(d1), ao = milli(other), af = milli(f1), as = milli(sss), ar = milli(rep), asf = milli(sflat);
        const bool pass = a1 >= kNrPssMilli && 10u * a1 >= kNrOtherX10 * static_cast<uint32_t>(ao) && af >= kNrFlatMilli &&
                          as >= kNrSssMilli && ar <= kNrRepMilli && asf >= kNrSflatMilli && vis >= kNrVisMin;
        /* reported: of those that pass, the highest correlation peak; none passing, the best pattern */
        if (pass) {
            if (res_.nr_pass && p1 <= nr_best_p1_) return;
            nr_best_p1_ = p1;
        } else {
            if (res_.nr_pass || d1 <= nr_best_pat_) return;
            nr_best_pat_ = d1;
        }
        const int16_t cfo = static_cast<int16_t>(ms::iround((fbest - fr) / 10.0f));
        res_.nr_pass = pass ? 1 : 0;
        res_.nr_root = c.root;
        res_.nr_raster = c.raster;
        res_.nr_sc = c.cfo;
        res_.nr_vis = static_cast<uint8_t>(vis);
        res_.nr_cfo_10hz = cfo;
        res_.nr_pss_milli = a1;
        res_.nr_other_milli = ao;
        res_.nr_flat_milli = af;
        res_.nr_sss_milli = as;
        res_.nr_rep_milli = ar;
        res_.nr_sflat_milli = asf;
        res_.nr_pmr_x10 = x10(c.pmr);
        /* on the sync raster: the hypothesis at the raster point itself, the fine frequency within the receiver's error */
        res_.nr_key = (pass && c.cfo == 0 && cfo <= kNrCfoMax10Hz && cfo >= -kNrCfoMax10Hz) ? 1 : 0;
    }

    /* the LTE keys are complete: the NR search (asked for, key A holds), else done */
    Stage lte_end() const { return (nr_req_ && res_.key_a) ? kStNrTmpl : (n3_req_ ? kStN3Fold : kStDone); }

    /* ---------------------------------------------------------- NR, 30 kHz SCS (FLAG_NR30)
     * The park is centred on a sync raster point (the M0's). At 1.92 Msps a 30 kHz symbol is 64 samples with a
     * 4.5-sample CP (5.5 for the first of each 0.5 ms): key A' is the lag-64 product of the stored capture folded
     * over the 0.5 ms slot, the 14 CP windows at their best alignment (no real-time work: the capture only).
     * The PSS's 127 subcarriers span 3.8 MHz: only those within +-720 kHz (~49, 38 %) are inside the passband;
     * B' as at 15 kHz on those, at the park's centre only (offsets of +-1, +-2 subcarriers are searched: a PSS
     * is found at 0), the SSS 137 samples (two symbols) later. An m-sequence decimated by 2 is the same
     * m-sequence: a 15 kHz PSS reads ~0.5 as a 30 kHz pattern; key A' (the 30 kHz CP) keeps them apart. */
    static constexpr int kN3Sym = 64;
    static constexpr int kN3Win = 14;
    static constexpr int32_t kN3SssLag = 137;
    /* the CP windows of the lag-64 product in the slot: [kN3W0[l], kN3W0[l] + kN3WL[l]) (symbol starts 0, 69.5,
     * 138, ... 68.5 apart; the CP 5.5 / 4.5 samples; whole samples inside it) */
    static constexpr uint16_t kN3W0[kN3Win] = {64, 134, 202, 271, 339, 408, 476, 545, 613, 682, 750, 819, 887, 956};
    static constexpr uint8_t kN3WL[kN3Win] = {6, 4, 5, 4, 5, 4, 5, 4, 5, 4, 5, 4, 5, 4};

    /* the fold_ array holds floats here (memcpy, as key_a: no int32 / float aliasing) */
    float n3_get(size_t i) const {
        float v;
        std::memcpy(&v, &fold_[i], sizeof(float));
        return v;
    }
    void n3_put(size_t i, float v) { std::memcpy(&fold_[i], &v, sizeof(float)); }
    void n3_fold() {
        for (size_t i = 0; i < 2 * kSlot; i++) n3_put(i, 0.0f);
        float e = 0.0f;
        uint32_t ph = kN3Sym % kSlot;
        for (size_t n = kN3Sym; n < kCapture; n++) {
            const cpx a = y(n), b = y(n - kN3Sym);
            n3_put(2 * ph, n3_get(2 * ph) + a.re * b.re + a.im * b.im);
            n3_put(2 * ph + 1, n3_get(2 * ph + 1) + a.im * b.re - a.re * b.im);
            e += ms::cmag2(a);
            if (++ph == kSlot) ph = 0;
        }
        n3_r0_ = e / static_cast<float>(kCapture - kN3Sym);
        /* prefix sums in place */
        float re = 0.0f, im = 0.0f;
        for (size_t i = 0; i < kSlot; i++) {
            re += n3_get(2 * i);
            im += n3_get(2 * i + 1);
            n3_put(2 * i, re);
            n3_put(2 * i + 1, im);
        }
    }
    cpx n3_win(uint32_t a, uint32_t len) const {
        a %= kSlot;
        const uint32_t e = a + len;
        auto at = [&](uint32_t i) { return i ? cpx{n3_get(2 * (i - 1)), n3_get(2 * (i - 1) + 1)} : cpx{0.0f, 0.0f}; };
        if (e <= kSlot) return ms::csub(at(e), at(a));
        return ms::cadd(ms::csub(at(kSlot), at(a)), at(e - kSlot));
    }
    void n3_key_a() {
        float best = 0.0f, sum = 0.0f;
        uint32_t at = 0;
        cpx bm{0.0f, 0.0f};
        uint32_t cpn = 0;
        for (int l = 0; l < kN3Win; l++) cpn += kN3WL[l];
        for (uint32_t p0 = 0; p0 < kSlot; p0++) {
            cpx m{0.0f, 0.0f};
            for (int l = 0; l < kN3Win; l++) m = ms::cadd(m, n3_win(p0 + kN3W0[l], kN3WL[l]));
            const float a = ms::cmag(m);
            sum += a;
            if (a > best) {
                best = a;
                at = p0;
                bm = m;
            }
        }
        float wmax = 0.0f, w[kN3Win];
        for (int l = 0; l < kN3Win; l++) {
            w[l] = ms::cmag(n3_win(at + kN3W0[l], kN3WL[l]));
            if (w[l] > wmax) wmax = w[l];
        }
        uint8_t nwin = 0;
        for (int l = 0; l < kN3Win; l++) nwin += (wmax > 0.0f && w[l] >= 0.25f * wmax) ? 1 : 0;
        const float per = static_cast<float>(kCapture - kN3Sym) / static_cast<float>(kSlot);
        const float score = n3_r0_ > 0.0f ? best / (n3_r0_ * static_cast<float>(cpn) * per) : 0.0f;
        const float mean = sum / static_cast<float>(kSlot);
        res_.a30_cp_milli = milli(score);
        res_.a30_pk_x10 = x10(mean > 0.0f ? best / mean : 0.0f);
        res_.a30_win = nwin;
        res_.a30_key = (res_.a30_cp_milli >= kA30CpMilli && res_.a30_pk_x10 >= kA30PkX10 && nwin >= kA30MinWin) ? 1 : 0;
        fa3_ = ms::fast_atan2(bm.im, bm.re) / ms::kTwoPi * 30000.0f; /* the offset modulo 30 kHz */
        res_.a30_cfo_hz = static_cast<int16_t>(ms::iround(fa3_));
        b30_ = ms::iround(fa3_ / 7500.0f);
        frac3_ = fa3_ - 7500.0f * static_cast<float>(b30_);
    }
    /* 30 kHz subcarrier k of a 64-sample symbol: index into a 64-point spectrum */
    static int k64(int k) { return (k + 64) & 63; }
    int n3_n0() const { return ms::iround(-fa3_ / 30000.0f); }
    float n3_f(int c) const { return fa3_ + 30000.0f * static_cast<float>(n3_n0() + c); }

    SIGDET_MS_COLD void n3_tmpl() {
        static constexpr uint8_t x0[7] = {0, 1, 1, 0, 1, 1, 1};
        for (int i = 0; i < 7; i++) nrx_[i] = x0[i];
        for (int i = 0; i + 7 < 127; i++) nrx_[i + 7] = static_cast<uint8_t>((nrx_[i + 4] + nrx_[i]) & 1);
        ready_ = false;
        const float w = ms::kTwoPi * frac3_ / static_cast<float>(kSampleRate);
        for (int r = 0; r < kNrRoots; r++) {
            for (auto& z : work_) z = cpx{0.0f, 0.0f};
            int vis = 0;
            for (int n = 0; n < 127; n++) {
                const int k = n - 64;
                if (k < -24 || k > 24) continue; /* +-720 kHz */
                work_[k64(k)] = cpx{nr_d(r, n), 0.0f};
                vis++;
            }
            fft_.run(work_, kN3Sym, true);
            const float g = 1.0f / std::sqrt(static_cast<float>(vis) * static_cast<float>(kN3Sym));
            for (int n = 0; n < 256; n++) {
                if (n < kN3Sym) {
                    const float a = w * static_cast<float>(n);
                    work_[n] = ms::cmul(ms::cscale(work_[n], g), cpx{ms::fcos(a), ms::fsin(a)});
                } else {
                    work_[n] = cpx{0.0f, 0.0f};
                }
            }
            fft_.run(work_, 256, false);
            for (int j = 0; j < 128; j++) {
                const cpx p = work_[(j - 64 + 256) & 255];
                tmpl_[r][j] = cpx{p.re, -p.im};
            }
        }
        for (auto& h : hyp_) h = Hyp{};
        res_.nr_done = 1;
        res_.nr_scs = 30;
    }
    void n3_pass1_block(size_t b) {
        const size_t t0 = b * kBlock;
        for (size_t n = 0; n < 256; n++) work_[n] = y(t0 + n);
        fft_.run(work_, 256, false);
        const int n0 = n3_n0();
        for (int c = -kNrSc; c <= kNrSc; c++) {
            const int m = b30_ + 4 * (n0 + c); /* 30 kHz = four 7.5 kHz bins */
            for (int r = 0; r < kNrRoots; r++) {
                const cpx* T = tmpl_[r];
                for (int j = 0; j < 128; j++) prod_[j] = ms::cmul(work_[(m + j - 64 + 512) & 255], T[j]);
                fft_.run(prod_, 128, true);
                Hyp& h = hyp_[(c + kNrSc) * kNrRoots + r];
                float s = 0.0f, best = 0.0f;
                int bi = 0;
                for (int i = 0; i < 64; i++) {
                    const float v = ms::cmag2(prod_[i]);
                    s += v;
                    if (v > best) {
                        best = v;
                        bi = i;
                    }
                }
                h.sum += s;
                add_peak(h, best, static_cast<int32_t>(t0 + 2 * static_cast<size_t>(bi)));
            }
        }
    }
    void n3_pick() {
        ncand_ = 0;
        for (int hi = 0; hi < kNrNumSc * kNrRoots; hi++) {
            const Hyp& h = hyp_[hi];
            if (!hcount_ || h.sum <= 0.0f) continue;
            const float mean = h.sum / static_cast<float>(hcount_);
            for (const Peak& p : h.top) {
                if (p.t < 0) continue;
                const float pmr = p.v / mean;
                if (pmr < kPass1Min) continue;
                const Cand c{0, static_cast<int8_t>(hi / kNrRoots - kNrSc), static_cast<uint8_t>(hi % kNrRoots), p.t, pmr};
                int at = ncand_;
                while (at > 0 && cands_[at - 1].pmr < pmr) at--;
                if (at >= kMaxCands) continue;
                for (int j = (ncand_ < kMaxCands ? ncand_ : kMaxCands - 1); j > at; j--) cands_[j] = cands_[j - 1];
                cands_[at] = c;
                if (ncand_ < kMaxCands) ncand_++;
            }
        }
        res_.nr_cands = static_cast<uint8_t>(ncand_);
    }
    bool inside3(int32_t t) const { return t >= 0 && static_cast<size_t>(t) + kN3Sym <= kCapture; }
    float corr3(int32_t t, const cpx* q) const {
        if (!inside3(t)) return 0.0f;
        float re = 0.0f, im = 0.0f;
        for (int n = 0; n < kN3Sym; n++) {
            const cpx a = y(static_cast<size_t>(t) + n);
            re += a.re * q[n].re - a.im * q[n].im;
            im += a.re * q[n].im + a.im * q[n].re;
        }
        return re * re + im * im;
    }
    void spec3(int32_t t, float f_hz) {
        const float w = -ms::kTwoPi * f_hz / static_cast<float>(kSampleRate);
        const cpx step{ms::fcos(w), ms::fsin(w)};
        cpx rot{1.0f, 0.0f};
        for (int n = 0; n < kN3Sym; n++) {
            work_[n] = inside3(t) ? ms::cmul(y(static_cast<size_t>(t) + n), rot) : cpx{0.0f, 0.0f};
            rot = ms::cmul(rot, step);
        }
        fft_.run(work_, kN3Sym, false);
    }
    void n3_pattern(int r, int n_lo, int n_hi, float& diff, float& flat) const {
        float e = 0.0f, e2 = 0.0f, de = 0.0f;
        cpx d{0.0f, 0.0f}, prev{0.0f, 0.0f};
        for (int n = n_lo; n <= n_hi; n++) {
            const cpx z = ms::cscale(work_[k64(n - 64)], nr_d(r, n));
            const float m = ms::cmag2(z);
            e += m;
            e2 += m * m;
            if (n > n_lo) {
                d = ms::cadd(d, ms::cmulc(prev, z));
                de += 0.5f * (ms::cmag2(prev) + m);
            }
            prev = z;
        }
        const float k = static_cast<float>(n_hi - n_lo + 1);
        flat = e2 > 0.0f ? e * e / (k * e2) : 0.0f;
        diff = de > 0.0f ? ms::cmag(d) / de : 0.0f;
    }
    void n3_pass2(int ci) {
        const Cand& c = cands_[ci];
        const float fc = n3_f(c.cfo);
        int n_lo = 127, n_hi = -1;
        for (int n = 0; n < 127; n++) {
            const float f = fc + 30000.0f * static_cast<float>(n - 64);
            if (f >= -kNrEdgeHz && f <= kNrEdgeHz) {
                if (n < n_lo) n_lo = n;
                n_hi = n;
            }
        }
        const int vis = n_hi >= n_lo ? n_hi - n_lo + 1 : 0;
        if (vis < 2 || vis > 63) return;
        cpx* p = pss_[kRoots - 1];
        for (auto& z : work_) z = cpx{0.0f, 0.0f};
        for (int n = n_lo; n <= n_hi; n++) work_[k64(n - 64)] = cpx{nr_d(c.root, n), 0.0f};
        fft_.run(work_, kN3Sym, true);
        const float g = 1.0f / std::sqrt(static_cast<float>(vis) * static_cast<float>(kN3Sym));
        for (int n = 0; n < kN3Sym; n++) p[n] = ms::cscale(work_[n], g);
        float p1 = -1.0f, fbest = fc;
        int32_t t1 = c.t;
        for (int s = -6; s <= 6; s++) {
            const float f = fc + 2500.0f * static_cast<float>(s);
            const float wq = -ms::kTwoPi * f / static_cast<float>(kSampleRate);
            const cpx step{ms::fcos(wq), ms::fsin(wq)};
            cpx rot{1.0f, 0.0f};
            for (int n = 0; n < kN3Sym; n++) {
                q_[n] = ms::cmul(cpx{p[n].re, -p[n].im}, rot);
                rot = ms::cmul(rot, step);
            }
            for (int d = -3; d <= 3; d++) {
                const float v = corr3(c.t + d, q_);
                if (v > p1) {
                    p1 = v;
                    fbest = f;
                    t1 = c.t + d;
                }
            }
        }
        spec3(t1, fbest);
        float d1 = 0.0f, f1 = 0.0f, other = 0.0f;
        for (int r = 0; r < kNrRoots; r++) {
            float d, fl;
            n3_pattern(r, n_lo, n_hi, d, fl);
            if (r == c.root) {
                d1 = d;
                f1 = fl;
            } else if (d > other) {
                other = d;
            }
        }
        float sss = 0.0f, rep = 1.0f, sflat = 0.0f;
        if (inside3(t1 + kN3SssLag)) {
            for (int n = n_lo; n <= n_hi; n++) prod_[n] = ms::cscale(work_[k64(n - 64)], nr_d(c.root, n));
            spec3(t1 + kN3SssLag, fbest);
            cpx s2{0.0f, 0.0f}, sd{0.0f, 0.0f};
            float e2 = 0.0f, e1 = 0.0f, ye = 0.0f, ye2 = 0.0f;
            for (int n = n_lo; n <= n_hi; n++) {
                const cpx yv = work_[k64(n - 64)];
                const float m = ms::cmag2(yv);
                ye += m;
                ye2 += m * m;
                const cpx w = ms::cmulc(yv, prod_[n]);
                s2 = ms::cadd(s2, ms::cmul(w, w));
                e2 += ms::cmag2(w);
                sd = ms::cadd(sd, ms::cscale(w, nr_d(c.root, n)));
                e1 += ms::cmag(w);
            }
            sss = e2 > 0.0f ? ms::cmag(s2) / e2 : 0.0f;
            rep = e1 > 0.0f ? ms::cmag(sd) / e1 : 1.0f;
            sflat = ye2 > 0.0f ? ye * ye / (static_cast<float>(vis) * ye2) : 0.0f;
        }
        const uint16_t a1 = milli(d1), ao = milli(other), af = milli(f1), as = milli(sss), ar = milli(rep), asf = milli(sflat);
        const bool pass = a1 >= kNrPssMilli && 10u * a1 >= kNrOtherX10 * static_cast<uint32_t>(ao) && af >= kNrFlatMilli &&
                          as >= kN3SssMilli && ar <= kNrRepMilli && asf >= kNrSflatMilli && vis >= kN3VisMin;
        if (pass) {
            if (res_.nr_pass && p1 <= nr_best_p1_) return;
            nr_best_p1_ = p1;
        } else {
            if (res_.nr_pass || d1 <= nr_best_pat_) return;
            nr_best_pat_ = d1;
        }
        const int16_t cfo = static_cast<int16_t>(ms::iround(fbest / 10.0f));
        res_.nr_pass = pass ? 1 : 0;
        res_.nr_root = c.root;
        res_.nr_raster = 0;
        res_.nr_sc = c.cfo;
        res_.nr_vis = static_cast<uint8_t>(vis);
        res_.nr_cfo_10hz = cfo;
        res_.nr_pss_milli = a1;
        res_.nr_other_milli = ao;
        res_.nr_flat_milli = af;
        res_.nr_sss_milli = as;
        res_.nr_rep_milli = ar;
        res_.nr_sflat_milli = asf;
        res_.nr_pmr_x10 = x10(c.pmr);
        /* on the raster point the park is centred on: offset 0, within the receiver's error */
        res_.nr_key = (pass && c.cfo == 0 && cfo <= kNrCfoMax10Hz && cfo >= -kNrCfoMax10Hz) ? 1 : 0;
    }

    static uint16_t x10(float v) {
        const float s = v * 10.0f;
        return static_cast<uint16_t>(s > 65535.0f ? 65535 : (s < 0.0f ? 0 : ms::iround(s)));
    }
    static uint16_t milli(float v) {
        const float s = v * 1000.0f;
        return static_cast<uint16_t>(s > 65535.0f ? 65535 : (s < 0.0f ? 0 : ms::iround(s)));
    }

    /* ---------------------------------------------------------- state */
    alignas(4) int8_t cap_[2 * kCapture];
    alignas(4) int8_t lin_[2 * (kBlock + kChunk)];
    int32_t fold_[2 * kSlot];
    cpx tmpl_[kRoots][128];
    cpx pss_[kRoots][kBlock];
    cpx zc_[kRoots][62];
    cpx work_[256];
    cpx prod_[128];
    cpx q_[kBlock];
    ms::Fft<256> fft_{};
    Hyp hyp_[kHyps]{};
    Cand cands_[kMaxCands]{};
    Result res_{};
    cpx dc_{0.0f, 0.0f};  /* the stored capture's */
    cpx pdc_{0.0f, 0.0f}; /* the park's */
    float r0_{1.0f};
    float best_pss1_{-1.0f};
    float best_p1_{-1.0f};
    float fa_{0.0f};       /* key A's offset modulo a subcarrier (Hz) */
    float frac_{0.0f};     /* fa_ less the nearest whole 7.5 kHz bin (b0_) */
    int b0_{0};
    float win_f_{0.0f};    /* the reported candidate's frequency and peak (for the refinement) */
    int32_t win_t_{0};
    float ref_best_{-1.0f};
    float ref_f_{0.0f};
    float ref_v_[2 * kAliasSc + 1]{}; /* each move's best correlation on the grid (-1: outside the search) */
    uint32_t slot_at_{0}; /* key A's best slot alignment (the park's sample index mod 960) */
    uint32_t hcount_{0};   /* pass-1 correlation values each hypothesis summed */
    size_t n_{0};      /* stored */
    uint32_t park_{0}; /* samples the park takes */
    uint32_t total_{0};
    int64_t sum_i_{0}, sum_q_{0};
    uint64_t pow_{0};
    uint32_t lag_n_{0};
    uint32_t phase_{0}; /* the park's sample index mod kSlot */
    int idx_{0};
    int ncand_{0};
    int cand_{0};
    Stage stage_{kStCapture};
    bool ready_{false};
    bool nr_req_{false};
    bool n3_req_{false};
    float n3_r0_{0.0f};
    float fa3_{0.0f};
    float frac3_{0.0f};
    int b30_{0};
    float nr_best_p1_{-1.0f};
    float nr_best_pat_{-1.0f};
    uint8_t nrx_[127]{}; /* the NR PSS m-sequence x(0..126) */
};

}  // namespace lte
}  // namespace sigdet

#endif /*__SIGDET_LTE_HPP__*/
