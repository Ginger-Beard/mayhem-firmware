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

/* verify=mod of Signature Detect (PSDM MODE_VERIFY): is the energy a rule
 * listed something modulated, or a bare line (a spur, a comb tooth), a gated
 * line, a mains-modulated line, several lines or clicks? Header only, no
 * ChibiOS (host tested against tools/verify_proto/vp/fwmod.py, the reference,
 * and the prototype's thresholds); receive only, nothing is decoded.
 *
 * Front end: the meter's 4-sums (1 Msps, the target at DC; add4() / cic()
 * as MorseRx) into a 3rd order CIC by R: the largest power of 2 (32 at most,
 * 2 at least) whose rate is at least 2.5 x the rule width, so the width fills
 * at most 40 % of the band and the rest gives the noise floor. A rule wider
 * than 200 kHz is judged on the 500 kHz around its peak.
 *
 * Per CIC sample: the block power (32 samples, at least 0.25 ms) and |y|^4,
 * the discriminator 2 Im(y y'*) / (|y|^2 + |y'|^2) through asin and the
 * envelope, both averaged to ~2 kS/s into DFTs at 1..8 x 60 and 50 Hz and 4
 * neighbours each (the mains test). Every 4.096 ms a 256 point frame (MorseRx's
 * periodic Hann window, twiddles and FFT): the power per bin (equalised by the
 * CIC's droop) into the frame average, and per frame the peak bin of the width,
 * its interpolated position, the power within +-2, +-5 and +-8 bins of it and
 * in the width, and the sideband pair coherence E[X(p+k) X(p-k) X(p)*^2] for
 * k = 3..8 (AM positive, FM-like mains ripple negative).
 *
 * At the end (finish()): the noise per bin (the lowest 40 % of the frame
 * average over the usable bins, corrected for that estimator's bias), the
 * frames with the signal on, then the prototype's check 1 (CARRIER: a clean
 * line, or a narrow line with ripple or noise skirts; MOD; NOSIG under 3 dB in
 * the width) and its check 2's burst (PULSED: short bursts on a fixed period,
 * or a keyed line), impulse (IMPULSE), mains (MAINS: >= 3 harmonics 10 x their
 * neighbours) and lines (LINES: several steady lines of similar power) tests.
 * verify=mod passes on V_MOD only; V_NOSIG means nothing was on during the
 * park (no verdict). */

#ifndef __SIGDET_VERIFY_HPP__
#define __SIGDET_VERIFY_HPP__

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "sigdet_meter.hpp" /* PowerMeter::fast_log2 */
#include "sigdet_vfy.hpp"   /* the report (common: the app reads it) */

namespace sigdet {
namespace vfy {

constexpr size_t kN = 256;
constexpr uint32_t kRMin = 2;
constexpr size_t kMaxFrames = 256;
constexpr size_t kMaxBlocks = 1536;
constexpr size_t kMains = 2 * 8 * 5; /* 60 and 50 Hz, 8 harmonics, the harmonic and 4 neighbours */

/* Mean of the lowest 40 % of Gamma(F, 1/F) variates (the noise floor
 * estimator's bias), F = 1..192 (vp/checks.py low_half_correction). */
constexpr float kLowHalf[192] = {
    0.233265f, 0.401784f, 0.493472f, 0.553187f, 0.595485f, 0.627725f, 0.653328f, 0.674184f, 0.691645f, 0.706637f, 0.719554f, 0.730901f,
    0.740929f, 0.749991f, 0.758120f, 0.765511f, 0.772232f, 0.778417f, 0.784134f, 0.789412f, 0.794318f, 0.798888f, 0.803157f, 0.807184f,
    0.810962f, 0.814531f, 0.817912f, 0.821110f, 0.824136f, 0.827016f, 0.829752f, 0.832368f, 0.834875f, 0.837264f, 0.839550f, 0.841758f,
    0.843867f, 0.845878f, 0.847818f, 0.849691f, 0.851498f, 0.853234f, 0.854924f, 0.856541f, 0.858117f, 0.859636f, 0.861112f, 0.862541f,
    0.863925f, 0.865270f, 0.866578f, 0.867847f, 0.869075f, 0.870274f, 0.871436f, 0.872565f, 0.873668f, 0.874743f, 0.875794f, 0.876819f,
    0.877819f, 0.878794f, 0.879747f, 0.880677f, 0.881584f, 0.882473f, 0.883345f, 0.884194f, 0.885022f, 0.885837f, 0.886629f, 0.887410f,
    0.888174f, 0.888919f, 0.889653f, 0.890372f, 0.891078f, 0.891771f, 0.892442f, 0.893109f, 0.893763f, 0.894403f, 0.895033f, 0.895653f,
    0.896260f, 0.896857f, 0.897444f, 0.898022f, 0.898590f, 0.899146f, 0.899696f, 0.900237f, 0.900769f, 0.901293f, 0.901807f, 0.902312f,
    0.902812f, 0.903304f, 0.903788f, 0.904265f, 0.904736f, 0.905199f, 0.905654f, 0.906104f, 0.906549f, 0.906986f, 0.907417f, 0.907842f,
    0.908257f, 0.908671f, 0.909079f, 0.909482f, 0.909879f, 0.910272f, 0.910659f, 0.911039f, 0.911416f, 0.911789f, 0.912157f, 0.912520f,
    0.912877f, 0.913232f, 0.913582f, 0.913928f, 0.914270f, 0.914607f, 0.914941f, 0.915271f, 0.915597f, 0.915919f, 0.916238f, 0.916553f,
    0.916864f, 0.917173f, 0.917477f, 0.917779f, 0.918077f, 0.918371f, 0.918660f, 0.918945f, 0.919227f, 0.919509f, 0.919787f, 0.920064f,
    0.920338f, 0.920608f, 0.920876f, 0.921142f, 0.921405f, 0.921665f, 0.921923f, 0.922178f, 0.922430f, 0.922681f, 0.922928f, 0.923174f,
    0.923417f, 0.923656f, 0.923895f, 0.924131f, 0.924365f, 0.924597f, 0.924827f, 0.925055f, 0.925279f, 0.925502f, 0.925724f, 0.925944f,
    0.926162f, 0.926377f, 0.926591f, 0.926803f, 0.927014f, 0.927222f, 0.927429f, 0.927634f, 0.927837f, 0.928038f, 0.928238f, 0.928436f,
    0.928633f, 0.928828f, 0.929021f, 0.929213f, 0.929403f, 0.929592f, 0.929779f, 0.929964f, 0.930149f, 0.930331f, 0.930513f, 0.930693f};

/* sin and cos for |x| <= pi / 2 (Taylor to x^11 / x^12: < 1e-7). */
inline float sin_q(float x) {
    const float x2 = x * x;
    return x * (1.0f - x2 / 6.0f * (1.0f - x2 / 20.0f * (1.0f - x2 / 42.0f * (1.0f - x2 / 72.0f * (1.0f - x2 / 110.0f)))));
}
inline float cos_q(float x) {
    const float x2 = x * x;
    return 1.0f - x2 / 2.0f * (1.0f - x2 / 12.0f * (1.0f - x2 / 30.0f * (1.0f - x2 / 56.0f * (1.0f - x2 / 90.0f * (1.0f - x2 / 132.0f)))));
}

/* asin for |x| <= 1 (Abramowitz and Stegun 4.4.46: |error| <= 2e-8). */
inline float asin_f(float x) {
    const bool neg = x < 0.0f;
    if (neg) x = -x;
    if (x > 1.0f) x = 1.0f;
    const float p = 1.5707963050f + x * (-0.2145988016f + x * (0.0889789874f + x * (-0.0501743046f + x * (0.0308918810f + x * (-0.0170881256f + x * (0.0066700901f + x * -0.0012624911f))))));
    const float r = 1.5707963268f - std::sqrt(1.0f - x) * p;
    return neg ? -r : r;
}

inline int16_t cdb(float ratio) {
    const float db = 1000.0f * 0.30103f * PowerMeter::fast_log2(ratio > 1e-6f ? ratio : 1e-6f);
    return static_cast<int16_t>(db < -32000.0f ? -32000 : (db > 32000.0f ? 32000 : db));
}
inline int16_t milli(float v) {
    const float m = v * 1000.0f;
    return static_cast<int16_t>(m < -32000.0f ? -32000 : (m > 32000.0f ? 32000 : m));
}

/* The FFT tables and code MorseRx uses (passed in: PSDM shares MorseRx's). */
struct FftTables {
    const float* hann; /* kN */
    const float* twr;  /* kN / 2: cos */
    const float* twi;  /* kN / 2: -sin */
};

/* Bit reversal and the 8 radix-2 levels of a 256 point FFT, in place (the
 * arithmetic of MorseRx::window() / fft_levels()). */
inline void fft256(float* re, float* im, const FftTables& t) {
    for (size_t i = 1, j = 0; i < kN; i++) {
        size_t bit = kN >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            std::swap(re[i], re[j]);
            std::swap(im[i], im[j]);
        }
    }
    for (size_t l = 0; l < 8; l++) {
        const size_t half = static_cast<size_t>(1) << l, len = half << 1, step = kN / len;
        for (size_t i = 0; i < kN; i += len) {
            for (size_t k = 0; k < half; k++) {
                const float wr = t.twr[k * step], wi = t.twi[k * step];
                const size_t a = i + k, b = a + half;
                const float tr = re[b] * wr - im[b] * wi;
                const float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

class Verifier {
   public:
    /* A new park: the rule width (Hz) and the park's length (ms, 50..kMaxMs).
     * Once a park, so built for size (PSDM is -O3), as finish(). */
    __attribute__((optimize("Os"))) void begin(uint32_t bw_hz, uint32_t ms, const FftTables& t) {
        tab_ = t;
        bw_ = bw_hz ? bw_hz : 12500;
        ms_ = ms < 50 ? 50 : (ms > kMaxMs ? kMaxMs : ms);
        r_ = 32;
        while (r_ > kRMin && 1000000.0f / static_cast<float>(r_) < 2.5f * static_cast<float>(bw_)) r_ >>= 1;
        fs_ = 1000000.0f / static_cast<float>(r_);
        hop_ = 128u * (32u / r_);
        blk_ = std::max<uint32_t>(32u, static_cast<uint32_t>(fs_ / 4000.0f));
        dec_ = std::max<uint32_t>(1u, static_cast<uint32_t>(fs_ / 2000.0f));
        ny_ = ms_ * 1000u / r_;
        nframes_ = ny_ >= kN ? std::min<uint32_t>(kMaxFrames, (ny_ - kN) / hop_ + 1) : 0;
        nblocks_ = std::min<uint32_t>(kMaxBlocks, ny_ / blk_);
        nser_ = ny_ / dec_;
        /* |H(f)|^2 of the 4-sum and the CIC at the fftshifted bins */
        const float bin = fs_ / kN;
        constexpr float kPi = 3.14159265358979f;
        nusable_ = 0;
        float h2sum = 0.0f;
        for (size_t j = 0; j < kN; j++) {
            const float f = (static_cast<float>(j) - kN / 2) * bin;
            float h = boxcar(kPi * f * 4.0f / 4000000.0f, kPi * f / 4000000.0f, 4.0f);
            if (r_ > 1) {
                const float c = boxcar(kPi * f * static_cast<float>(r_) / 1000000.0f, kPi * f / 1000000.0f, static_cast<float>(r_));
                h *= c * c * c;
            }
            const float h2 = h * h;
            h2sum += h2;
            h2eq_[j] = 1.0f / (h2 > 1e-3f ? h2 : 1e-3f);
            usable_[j] = h2 > 0.0630957344f; /* 10^-1.2 */
            if (usable_[j]) nusable_++;
        }
        h2mean_ = h2sum / kN;
        int wb = static_cast<int>(static_cast<float>(bw_) / 2.0f / bin);
        const int cap = static_cast<int>(nusable_ / 2) - kLh - 1;
        if (wb > cap) wb = cap;
        if (wb < kLh + 2) wb = kLh + 2;
        lo_ = static_cast<int>(kN / 2) - wb;
        hi_ = static_cast<int>(kN / 2) + wb + 1;
        /* mains DFTs: the harmonic and 4 neighbours (4 and 7 DFT spacings away) */
        const float fs2 = fs_ / static_cast<float>(dec_);
        const float df = nser_ ? fs2 / static_cast<float>(nser_) : 0.0f;
        static constexpr float kOff[5] = {0.0f, -4.0f, 4.0f, -7.0f, 7.0f};
        for (size_t fam = 0; fam < 2; fam++) {
            for (size_t k = 0; k < 8; k++) {
                for (size_t o = 0; o < 5; o++) {
                    Dft& d = dft_[(fam * 8 + k) * 5 + o];
                    const float f = static_cast<float>(k + 1) * (fam ? 50.0f : 60.0f) + kOff[o] * df;
                    const float w = 2.0f * kPi * f / fs2;
                    d = Dft{};
                    d.sr = cos_q(w);
                    d.si = -sin_q(w);
                    d.pr = 1.0f;
                }
            }
        }
        std::fill(std::begin(s_), std::end(s_), 0.0f);
        ia1_ = ia2_ = ia3_ = ib1_ = ib2_ = ib3_ = 0;
        za1_ = za2_ = za3_ = zb1_ = zb2_ = zb3_ = 0;
        dec4_ = 0;
        n4_ = 0;
        n_ = 0;
        frames_ = 0;
        blocks_ = 0;
        bp_acc_ = p4_acc_ = 0.0f;
        bn_ = 0;
        prev_r_ = prev_i_ = 0.0f;
        ds_ = es_ = 0.0f;
        dn_ = 0;
        ser_ = 0;
        sum_d_ = sum_e_ = 0.0f;
        done_ = false;
    }

    /* One 4-sum of the meter (sigdet_meter.hpp feed); cic() after the loop. */
    void add4(int32_t a, int32_t b) {
        if (n4_ < k4) {
            a4_[n4_] = static_cast<int16_t>(a);
            b4_[n4_] = static_cast<int16_t>(b);
            n4_++;
        }
    }

    /* The 4-sums kept since the last call through the CIC (MorseRx's, by R). */
    void cic() {
        uint32_t ia1 = ia1_, ia2 = ia2_, ia3 = ia3_, ib1 = ib1_, ib2 = ib2_, ib3 = ib3_;
        const float scale = 1.0f / static_cast<float>(r_ * r_ * r_);
        for (size_t k = 0; k < n4_ && !done_; k++) {
            ia1 += static_cast<uint32_t>(static_cast<int32_t>(a4_[k]));
            ia2 += ia1;
            ia3 += ia2;
            ib1 += static_cast<uint32_t>(static_cast<int32_t>(b4_[k]));
            ib2 += ib1;
            ib3 += ib2;
            if (++dec4_ < r_) continue;
            dec4_ = 0;
            const uint32_t a1 = ia3 - za1_, a2 = a1 - za2_, a3 = a2 - za3_;
            za1_ = ia3;
            za2_ = a1;
            za3_ = a2;
            const uint32_t b1 = ib3 - zb1_, b2 = b1 - zb2_, b3 = b2 - zb3_;
            zb1_ = ib3;
            zb2_ = b1;
            zb3_ = b2;
            push(static_cast<float>(static_cast<int32_t>(a3)) * scale, static_cast<float>(static_cast<int32_t>(b3)) * scale);
        }
        ia1_ = ia1, ia2_ = ia2, ia3_ = ia3, ib1_ = ib1, ib2_ = ib2, ib3_ = ib3;
        n4_ = 0;
    }

    /* One CIC output sample in the 4-sum's units (the host tests' input). */
    void push(float i, float q) {
        if (done_) return;
        const uint32_t n = n_++;
        ring_r_[n & (kN - 1)] = i;
        ring_i_[n & (kN - 1)] = q;
        const float p2 = i * i + q * q;
        /* blocks */
        if (blocks_ < nblocks_) {
            bp_acc_ += p2;
            p4_acc_ += p2 * p2;
            if (++bn_ == blk_) {
                blk_p_[blocks_] = bp_acc_ / static_cast<float>(blk_);
                blk_p4_[blocks_] = p4_acc_;
                blocks_++;
                bp_acc_ = p4_acc_ = 0.0f;
                bn_ = 0;
            }
        }
        /* discriminator and envelope into the mains series */
        float d = 0.0f;
        if (n) {
            const float num = 2.0f * (q * prev_r_ - i * prev_i_);
            const float den = p2 + prev_r_ * prev_r_ + prev_i_ * prev_i_ + 1e-9f;
            float v = num / den;
            v = v > 1.0f ? 1.0f : (v < -1.0f ? -1.0f : v);
            d = asin_f(v);
        }
        prev_r_ = i;
        prev_i_ = q;
        if (ser_ < nser_) {
            ds_ += d;
            es_ += std::sqrt(p2);
            if (++dn_ == dec_) {
                series(ds_ / static_cast<float>(dec_), es_ / static_cast<float>(dec_));
                ds_ = es_ = 0.0f;
                dn_ = 0;
            }
        }
        /* a frame every hop samples, once kN are in */
        if (n + 1 >= kN && ((n + 1 - kN) % hop_) == 0 && frames_ < nframes_) frame(n + 1 - kN);
        if (n_ >= ny_) done_ = true;
    }

    bool done() const { return done_; }
    uint32_t samples() const { return n_; }
    uint8_t r() const { return static_cast<uint8_t>(r_); }

    __attribute__((optimize("Os"))) void finish(Report& rep);

   private:
    static constexpr int kLh = 2, kK8 = 8, kK5 = 5, kNl = 2 * kLh + 1;
    static constexpr float kW2 = 96.0f;
    static constexpr size_t k4 = 1024;

    struct Frame {
        float pkf, L, B, Lk, Lw, zr, zi, zn;
        uint8_t pk;
    };
    struct Dft {
        float sr{0}, si{0}; /* e^{-jw} */
        float pr{1}, pi{0}; /* e^{-jwn} */
        float dr{0}, di{0}; /* sum of the phasor (a constant's DFT) */
        float xr{0}, xi{0}; /* discriminator series */
        float er{0}, ei{0}; /* envelope series */
    };

    static float boxcar(float x, float y, float m) {
        /* sin(x) / (m sin(y)), x = m y, 1 at 0 */
        if (y > -1e-9f && y < 1e-9f) return 1.0f;
        return sin_q(x) / (m * sin_q(y));
    }

    void series(float dv, float ev) {
        sum_d_ += dv;
        sum_e_ += ev;
        const bool renorm = (ser_ & 63) == 63;
        for (Dft& t : dft_) {
            t.xr += dv * t.pr;
            t.xi += dv * t.pi;
            t.er += ev * t.pr;
            t.ei += ev * t.pi;
            t.dr += t.pr;
            t.di += t.pi;
            const float nr = t.pr * t.sr - t.pi * t.si;
            const float ni = t.pr * t.si + t.pi * t.sr;
            t.pr = nr;
            t.pi = ni;
            if (renorm) {
                const float g = 1.5f - 0.5f * (nr * nr + ni * ni);
                t.pr *= g;
                t.pi *= g;
            }
        }
        ser_++;
    }

    void frame(uint32_t start) {
        float* re = re_;
        float* im = im_;
        for (size_t k = 0; k < kN; k++) {
            const uint32_t idx = (start + k) & (kN - 1);
            re[k] = ring_r_[idx] * tab_.hann[k];
            im[k] = ring_i_[idx] * tab_.hann[k];
        }
        fft256(re, im, tab_);
        /* fftshift: shifted bin j is FFT bin (j + 128) mod 256 */
        auto X = [&](int j, float& xr, float& xi) {
            const size_t b = static_cast<size_t>(j + kN / 2) & (kN - 1);
            xr = re[b];
            xi = im[b];
        };
        float* P = p_;
        for (int j = 0; j < static_cast<int>(kN); j++) {
            float xr, xi;
            X(j, xr, xi);
            P[j] = (xr * xr + xi * xi) * h2eq_[j];
            s_[j] += P[j];
        }
        int p = lo_;
        float best = P[lo_], B = 0.0f;
        for (int j = lo_; j < hi_; j++) {
            B += P[j];
            if (P[j] > best) {
                best = P[j];
                p = j;
            }
        }
        Frame& f = fr_[frames_++];
        f.pk = static_cast<uint8_t>(p);
        const int ii = p < 1 ? 1 : (p > static_cast<int>(kN) - 2 ? static_cast<int>(kN) - 2 : p);
        const float a = P[ii - 1], b = P[ii], c = P[ii + 1];
        const float den = a - 2.0f * b + c;
        float d = den != 0.0f ? 0.5f * (a - c) / den : 0.0f;
        d = d > 0.5f ? 0.5f : (d < -0.5f ? -0.5f : d);
        f.pkf = static_cast<float>(ii) + d;
        f.B = B;
        f.L = sum(P, p - kLh, p + kLh);
        f.Lk = sum(P, p - kK8, p + kK8);
        f.Lw = sum(P, p - kK5, p + kK5);
        f.zr = f.zi = f.zn = 0.0f;
        if (p - kK8 >= 0 && p + kK8 < static_cast<int>(kN)) {
            float cr, ci;
            X(p, cr, ci);
            const float m = cr * cr + ci * ci + 1e-12f;
            /* conj(c0)^2 / |c0|^2 */
            const float phr = (cr * cr - ci * ci) / m, phi = -2.0f * cr * ci / m;
            float sr = 0.0f, si = 0.0f, sn = 0.0f;
            for (int k = 3; k <= kK8; k++) {
                float ur, ui, dr, di;
                X(p + k, ur, ui);
                X(p - k, dr, di);
                sr += ur * dr - ui * di;
                si += ur * di + ui * dr;
                sn += std::sqrt((ur * ur + ui * ui) * (dr * dr + di * di));
            }
            f.zr = sr * phr - si * phi;
            f.zi = sr * phi + si * phr;
            f.zn = sn;
        }
    }

    static float sum(const float* P, int a, int b) {
        if (a < 0) a = 0;
        if (b > static_cast<int>(kN) - 1) b = static_cast<int>(kN) - 1;
        float s = 0.0f;
        for (int j = a; j <= b; j++) s += P[j];
        return s;
    }

    static float median(uint16_t* v, size_t n) {
        if (!n) return 0.0f;
        std::nth_element(v, v + n / 2, v + n);
        const float hi = v[n / 2];
        if (n & 1) return hi;
        std::nth_element(v, v + n / 2 - 1, v + n);
        return 0.5f * (hi + v[n / 2 - 1]);
    }

    uint8_t mains_count(bool env, size_t fam) const {
        const float mean = (env ? sum_e_ : sum_d_) / static_cast<float>(nser_);
        uint8_t cnt = 0;
        for (size_t k = 0; k < 8; k++) {
            float pw[5];
            for (size_t o = 0; o < 5; o++) {
                const Dft& t = dft_[(fam * 8 + k) * 5 + o];
                const float xr = (env ? t.er : t.xr) - mean * t.dr;
                const float xi = (env ? t.ei : t.xi) - mean * t.di;
                pw[o] = xr * xr + xi * xi;
            }
            const float b = 0.25f * (pw[1] + pw[2] + pw[3] + pw[4]);
            if (pw[0] >= 10.0f * b) cnt++;
        }
        return cnt;
    }

    FftTables tab_{};
    uint32_t bw_{12500}, ms_{kDefaultMs}, r_{32}, hop_{128}, blk_{32}, dec_{15};
    float fs_{31250.0f};
    uint32_t ny_{0}, nframes_{0}, nblocks_{0}, nser_{0};
    uint32_t nusable_{0};
    float h2mean_{0.0f};
    int lo_{0}, hi_{0};
    float h2eq_[kN]{};
    bool usable_[kN]{};
    float s_[kN]{};
    /* CIC */
    uint32_t ia1_{0}, ia2_{0}, ia3_{0}, ib1_{0}, ib2_{0}, ib3_{0};
    uint32_t za1_{0}, za2_{0}, za3_{0}, zb1_{0}, zb2_{0}, zb3_{0};
    uint32_t dec4_{0};
    int16_t a4_[k4]{}, b4_[k4]{};
    size_t n4_{0};
    /* samples */
    uint32_t n_{0};
    float ring_r_[kN]{}, ring_i_[kN]{};
    Frame fr_[kMaxFrames]{};
    uint32_t frames_{0};
    float blk_p_[kMaxBlocks]{}, blk_p4_[kMaxBlocks]{};
    uint32_t blocks_{0};
    float bp_acc_{0.0f}, p4_acc_{0.0f};
    uint32_t bn_{0};
    float prev_r_{0.0f}, prev_i_{0.0f};
    float ds_{0.0f}, es_{0.0f};
    uint32_t dn_{0}, ser_{0};
    float sum_d_{0.0f}, sum_e_{0.0f};
    Dft dft_[kMains]{};
    uint16_t runs_[kMaxBlocks / 2 + 1]{}, iv_[kMaxBlocks / 2 + 1]{};
    float re_[kN]{}, im_[kN]{}, p_[kN]{}; /* frame work (off the baseband thread's stack); finish() reuses them */
    bool done_{false};
};

inline __attribute__((optimize("Os"))) void Verifier::finish(Report& rep) {
    rep = Report{};
    rep.r = static_cast<uint8_t>(r_);
    rep.ms = static_cast<uint16_t>(ms_);
    const uint32_t F = frames_;
    rep.frames = static_cast<uint16_t>(F);
    if (F < 1) return;
    /* ---- the noise floor */
    float* tmp = p_;
    size_t nu = 0;
    for (size_t j = 0; j < kN; j++)
        if (usable_[j]) tmp[nu++] = s_[j] / static_cast<float>(F);
    const size_t kq = static_cast<size_t>(nu * 0.4f);
    float nf = 0.0f;
    if (kq) {
        std::nth_element(tmp, tmp + kq, tmp + nu);
        float s = 0.0f;
        for (size_t j = 0; j < kq; j++) s += tmp[j];
        nf = s / static_cast<float>(kq);
    }
    uint32_t feff = static_cast<uint32_t>(0.75f * static_cast<float>(F));
    feff = feff < 1 ? 1 : (feff > 192 ? 192 : feff);
    nf /= kLowHalf[feff - 1];
    if (nf <= 0.0f) nf = 1e-12f;
    rep.nf_cdb = cdb(nf);
    const float nb = static_cast<float>(hi_ - lo_);
    /* ---- frames with the signal on */
    const float thr_b = nb * nf * (1.0f + 6.0f / std::sqrt(nb / 1.5f));
    const float thr_l = 2.0f * kLh * nf + 30.0f * nf;
    auto on = [&](const Frame& f) { return f.B > thr_b || f.L > thr_l; };
    uint32_t fon = 0;
    float Ls = 0, Bs = 0, Lks = 0, Lws = 0, zr = 0, zn = 0;
    for (uint32_t k = 0; k < F; k++) {
        const Frame& f = fr_[k];
        if (!on(f)) continue;
        fon++;
        Ls += f.L;
        Bs += f.B;
        Lks += f.Lk;
        Lws += f.Lw;
        zr += f.zr;
        zn += f.zn;
    }
    rep.fon_milli = static_cast<uint16_t>(1000u * fon / F);
    const bool bursty1 = fon * 10 < F * 9; /* fon / F < 0.9 */
    if (bursty1) rep.flags |= F_BURSTY1;
    uint8_t c1v = V_NOSIG;
    float c1 = 0;
    if (fon >= 1) {
        const float Fo = static_cast<float>(fon);
        const float Lx = Ls - Fo * kNl * nf;
        const float Bx = Bs - Fo * nb * nf;
        const float rb = Bs / (Fo * nb * nf), rl = Ls / (Fo * nf);
        rep.snr_band_cdb = cdb(rb);
        rep.snr_line_cdb = cdb(rl);
        c1 = Bx > 0 ? std::min(Lx / Bx, 1.5f) : 0.0f;
        const float side = std::max(Bx - Lx, 0.0f) / std::max(Lx, 1e-9f);
        const float side_sigma = std::sqrt((nb - kNl) * Fo / 1.5f / 0.75f) * nf / std::max(Lx, 1e-9f);
        float lm = Ls / Fo, lv = 0;
        for (uint32_t k = 0; k < F; k++)
            if (on(fr_[k])) lv += (fr_[k].L - lm) * (fr_[k].L - lm);
        const float cv = std::sqrt(lv / Fo) / std::max(lm, 1e-9f);
        float wander = 0;
        if (fon >= 3) {
            float tm = 0, pm = 0;
            for (uint32_t k = 0; k < F; k++)
                if (on(fr_[k])) tm += static_cast<float>(k), pm += fr_[k].pkf;
            tm /= Fo;
            pm /= Fo;
            float sxx = 0, sxy = 0;
            for (uint32_t k = 0; k < F; k++)
                if (on(fr_[k])) {
                    const float dt = static_cast<float>(k) - tm;
                    sxx += dt * dt;
                    sxy += dt * (fr_[k].pkf - pm);
                }
            const float slope = sxx > 0 ? sxy / sxx : 0.0f;
            float r1 = 0, r2 = 0;
            for (uint32_t k = 0; k < F; k++)
                if (on(fr_[k])) {
                    const float r = (fr_[k].pkf - pm) - slope * (static_cast<float>(k) - tm);
                    r1 += r;
                    r2 += r * r;
                }
            r1 /= Fo;
            wander = std::sqrt(std::max(r2 / Fo - r1 * r1, 0.0f));
        }
        const float c1k = Bx > 0 ? std::min((Lks - Fo * (2 * kK8 + 1) * nf) / Bx, 1.5f) : 0.0f;
        float lfsd = 0;
        if (fon >= 3) {
            float a1 = 0, a2 = 0;
            for (uint32_t k = 0; k < F; k++) {
                const Frame& f = fr_[k];
                if (!on(f)) continue;
                float lf = (f.L - kNl * nf) / std::max(f.Lk - (2 * kK8 + 1) * nf, 1e-9f);
                lf = lf < 0 ? 0 : (lf > 1.2f ? 1.2f : lf);
                a1 += lf;
                a2 += lf * lf;
            }
            a1 /= Fo;
            lfsd = std::sqrt(std::max(a2 / Fo - a1 * a1, 0.0f));
        }
        const float amcorr = zn > 0 ? zr / zn : 0.0f;
        const float lfsd_max = 0.08f + 7.0f / std::max(rl, 1e-6f);
        const bool present = (rl >= 31.6227766f || rb >= 1.99526231f) && Lx > 0;
        if (!present) {
            c1v = V_NOSIG;
        } else if (c1 >= 0.80f && side <= std::max(0.012f, 3.0f * side_sigma) && (bursty1 || cv <= 0.35f) && wander <= 0.6f) {
            c1v = V_CARRIER;
        } else if (c1k >= 0.90f && amcorr < 0.3f && lfsd <= lfsd_max && wander <= 1.5f && (bursty1 || cv <= 0.5f)) {
            c1v = V_CARRIER;
        } else if (bursty1 && wander <= 1.0f) {
            const float c1w = Bx > 0 ? (Lws - Fo * (2 * kK5 + 1) * nf) / Bx : 0.0f;
            c1v = c1w >= 0.85f ? V_CARRIER : V_MOD;
        } else {
            c1v = V_MOD;
        }
        if (c1v == V_MOD && rb < 1.99526231f) c1v = V_NOSIG;
        rep.c1_milli = milli(c1);
        rep.c1k_milli = milli(c1k);
        rep.amcorr_milli = milli(amcorr);
        rep.lfsd_milli = milli(lfsd);
        rep.cv_milli = milli(cv);
        rep.wander_centi = static_cast<int16_t>(std::min(wander * 100.0f, 32000.0f));
        rep.side_milli = static_cast<uint16_t>(std::min(side * 1000.0f, 65535.0f));
    }
    rep.check1 = c1v;
    /* ---- blocks */
    const uint32_t nbk = blocks_;
    const float nt = nf * h2mean_ / kW2;
    const float thr = nt * (1.0f + 6.0f / std::sqrt(static_cast<float>(blk_)));
    uint32_t non = 0;
    float pon = 0, poff = 0;
    for (uint32_t k = 0; k < nbk; k++) {
        if (blk_p_[k] > thr) {
            non++;
            pon += blk_p_[k];
        } else {
            poff += blk_p_[k];
        }
    }
    rep.bon_milli = nbk ? static_cast<uint16_t>(1000u * non / nbk) : 0;
    float cratio = 1.0f;
    if (non && non < nbk) cratio = (pon / static_cast<float>(non)) / std::max(poff / static_cast<float>(nbk - non), 1e-9f);
    rep.contrast_cdb = cdb(cratio);
    const bool bursty = nbk && non * 100 < nbk * 85 && cratio >= 3.98107171f;
    if (bursty) rep.flags |= F_BURSTY;
    auto bon = [&](uint32_t k) { return blk_p_[k] > thr; };
    /* runs of on-blocks, their starts' intervals */
    size_t nr = 0, ni = 0;
    uint32_t last_start = 0;
    bool have_start = false;
    for (uint32_t k = 0; k < nbk; k++) {
        if (!bon(k) || (k && bon(k - 1))) continue;
        uint32_t e = k;
        while (e + 1 < nbk && bon(e + 1)) e++;
        runs_[nr++] = static_cast<uint16_t>(e - k + 1);
        if (have_start) iv_[ni++] = static_cast<uint16_t>(k - last_start);
        last_start = k;
        have_start = true;
    }
    const float blk_ms = static_cast<float>(blk_) / fs_ * 1000.0f;
    float burst_ms = 99.0f, period_ms = 0.0f, period_cv = 1.0f;
    if (nr) {
        rep.bursts = static_cast<uint16_t>(nr);
        if (nr >= 3) {
            float m = 0, v = 0;
            for (size_t k = 0; k < ni; k++) m += iv_[k];
            m /= static_cast<float>(ni);
            for (size_t k = 0; k < ni; k++) v += (iv_[k] - m) * (iv_[k] - m);
            period_cv = std::sqrt(v / static_cast<float>(ni)) / std::max(m, 1e-9f);
            period_ms = median(iv_, ni) * blk_ms;
        }
        burst_ms = median(runs_, nr) * blk_ms;
    }
    rep.burst_ms10 = static_cast<uint16_t>(std::min(burst_ms * 10.0f, 65535.0f));
    rep.period_ms10 = static_cast<uint16_t>(std::min(period_ms * 10.0f, 65535.0f));
    rep.period_cv_milli = static_cast<uint16_t>(std::min(period_cv * 1000.0f, 65535.0f));
    /* interior on-blocks */
    uint32_t nin_b = 0;
    float s2 = 0, s4 = 0;
    for (uint32_t k = 0; k < nbk; k++) {
        if (!bon(k) || (k > 0 && !bon(k - 1)) || (k + 1 < nbk && !bon(k + 1))) continue;
        nin_b++;
        s2 += blk_p_[k] * static_cast<float>(blk_);
        s4 += blk_p4_[k];
    }
    const uint32_t nin = nin_b * blk_;
    if (c1v == V_NOSIG) {
        rep.verdict = V_NOSIG;
        return;
    }
    if (c1v == V_CARRIER) {
        rep.verdict = (nin < 64 ? bursty1 : bursty) ? V_PULSED : V_CARRIER;
        return;
    }
    if (nin < 64) {
        rep.verdict = V_NOSIG;
        return;
    }
    rep.flags |= F_HAVE2;
    const float fin = static_cast<float>(nin);
    const float sk = std::max(s2 / fin - nt, 1e-9f);
    const float kappa = (s4 / fin - 4.0f * sk * nt - 2.0f * nt * nt) / (sk * sk);
    rep.kappa_centi = static_cast<int16_t>(std::max(std::min(kappa * 100.0f, 32000.0f), -32000.0f));
    /* mains */
    uint8_t mains = 0;
    if (nser_ >= 16) {
        for (size_t fam = 0; fam < 2; fam++) {
            for (int env = 0; env < (bursty ? 1 : 2); env++) {
                const uint8_t c = mains_count(env != 0, fam);
                if (c > mains) {
                    mains = c;
                    if (fam)
                        rep.flags |= F_MAINS50;
                    else
                        rep.flags &= static_cast<uint8_t>(~F_MAINS50);
                }
            }
        }
    }
    rep.mains_n = mains;
    /* several lines: the width's frame average */
    const int nw = hi_ - lo_;
    float* sx = re_;
    float* s3 = im_;
    float tot = 0;
    for (int j = 0; j < nw; j++) {
        sx[j] = s_[lo_ + j] / static_cast<float>(F) - nf;
        s3[j] = sx[j];
        tot += sx[j];
    }
    tot = std::max(tot, 1e-9f);
    float acc = 0;
    for (int pass = 0; pass < 3; pass++) {
        int k = 0;
        for (int j = 1; j < nw; j++)
            if (s3[j] > s3[k]) k = j;
        const int a = std::max(0, k - 2), b = std::min(nw, k + 3);
        for (int j = a; j < b; j++) {
            acc += s3[j];
            s3[j] = 0;
        }
    }
    const float c3 = std::min(acc / tot, 1.5f);
    int k1 = 0;
    for (int j = 1; j < nw; j++)
        if (sx[j] > sx[k1]) k1 = j;
    const float top = sx[k1];
    for (int j = std::max(0, k1 - 3); j < std::min(nw, k1 + 4); j++) sx[j] = 0;
    int k2 = 0;
    for (int j = 1; j < nw; j++)
        if (sx[j] > sx[k2]) k2 = j;
    const float lratio = std::max(sx[k2], 1e-9f) / std::max(top, 1e-9f);
    rep.c3_milli = milli(c3);
    rep.lines_cdb = cdb(lratio);
    uint8_t v;
    if (bursty && kappa > 4.0f && burst_ms <= 1.0f && c1 < 0.5f)
        v = V_IMPULSE;
    else if (bursty && burst_ms <= 5.0f && period_cv <= 0.05f)
        v = V_PULSED;
    else if (mains >= 3)
        v = V_MAINS;
    else if (c3 >= 0.95f && lratio >= 0.251188643f && !bursty)
        v = V_LINES;
    else if (bursty && c1 >= 0.5f && burst_ms <= 3.0f)
        v = V_PULSED;
    else
        v = V_MOD;
    rep.verdict = v;
}

}  // namespace vfy
}  // namespace sigdet

#endif /*__SIGDET_VERIFY_HPP__*/
