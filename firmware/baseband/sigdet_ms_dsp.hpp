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

/* DSP primitives of the measure park (sigdet_measure.hpp), ported as they
 * are from the PC measurement core (mayhem-build sigid_host sigid_dsp.hpp):
 * radix-2 FFT from a quarter-wave table, half-band decimator, NCO, Goertzel,
 * atan2, a two-level float accumulator, quickselect, peak finder.
 *
 * Header only, no ChibiOS, no heap, single-precision float only, and no libm
 * (PSDM links none: log, exp, sin and cos are the series below; sqrt is the
 * FPU's VSQRT with -fno-math-errno). Cycle notes are Cortex-M4F operation
 * counts. The host tests compile this file itself. */

#ifndef __SIGDET_MS_DSP_HPP__
#define __SIGDET_MS_DSP_HPP__

#include <cmath>
#include <cstdint>
#include <cstring>

#include "sigdet_feature.hpp" /* fv::flog2 / fv::fexp2 */

/* Code that runs once a phase or a park (set-up, end analysis): built for
 * size, as the verifier's begin() and finish(); the per-sample path stays at
 * the image's -O3. */
#define SIGDET_MS_COLD __attribute__((optimize("Os")))
/* Per-frame or per-sample work called from several places: one copy, -O3. */
#define SIGDET_MS_NOINLINE __attribute__((noinline))

namespace sigdet {
namespace ms {

constexpr float kPi = 3.14159265358979f;
constexpr float kTwoPi = 6.28318530717959f;

/* ------------------------------------------------------------------ math */
inline float flog2(float x) {
    return fv::flog2(x);
}
inline float fexp2(float y) {
    return fv::fexp2(y);
}
inline float fln(float x) {
    return 0.693147181f * fv::flog2(x);
}
inline float fexp(float x) {
    return fv::fexp2(1.44269504f * x);
}
inline float db10(float x) {
    return 3.01029996f * fv::flog2(x > 1e-30f ? x : 1e-30f);
}
/* round half away from zero (std::lround), floor, ceil for |x| < 2^31 */
inline int iround(float x) {
    return x >= 0.0f ? static_cast<int>(x + 0.5f) : -static_cast<int>(-x + 0.5f);
}
inline float fround(float x) {
    return static_cast<float>(iround(x));
}
inline int ifloor(float x) {
    const int i = static_cast<int>(x);
    return static_cast<float>(i) > x ? i - 1 : i;
}
inline int iceil(float x) {
    const int i = static_cast<int>(x);
    return static_cast<float>(i) < x ? i + 1 : i;
}
/* sin for |x| <= pi / 2 (Taylor to x^11: < 1e-7, the verifier's sin_q) */
inline float sin_q(float x) {
    const float x2 = x * x;
    return x * (1.0f - x2 / 6.0f * (1.0f - x2 / 20.0f * (1.0f - x2 / 42.0f * (1.0f - x2 / 72.0f * (1.0f - x2 / 110.0f)))));
}
/* sin and cos of any angle (range reduced to [-pi/2, pi/2]) */
SIGDET_MS_COLD inline float fsin(float x) {
    float k = fround(x / kTwoPi);
    x -= k * kTwoPi; /* [-pi, pi] */
    if (x > 0.5f * kPi) x = kPi - x;
    if (x < -0.5f * kPi) x = -kPi - x;
    return sin_q(x);
}
inline float fcos(float x) {
    return fsin(x + 0.5f * kPi);
}

/* ------------------------------------------------------------------ complex */
struct cpx {
    float re;
    float im;
};

inline cpx cadd(cpx a, cpx b) {
    return {a.re + b.re, a.im + b.im};
}
inline cpx csub(cpx a, cpx b) {
    return {a.re - b.re, a.im - b.im};
}
inline cpx cmul(cpx a, cpx b) {
    return {a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re};
}
/* a * conj(b) */
inline cpx cmulc(cpx a, cpx b) {
    return {a.re * b.re + a.im * b.im, a.im * b.re - a.re * b.im};
}
inline cpx cscale(cpx a, float s) {
    return {a.re * s, a.im * s};
}
inline float cmag2(cpx a) {
    return a.re * a.re + a.im * a.im;
}
inline float cmag(cpx a) {
    return std::sqrt(cmag2(a));
}

inline float sqr(float x) {
    return x * x;
}
inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}
inline int clampi(int x, int lo, int hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

/* atan2 to ~1e-5 rad (Abramowitz-Stegun 4.4.49 on [0,1] with octant
 * folding): ~25 cycles with the divide. */
inline float fast_atan2(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y);
    const float mx = ax > ay ? ax : ay;
    const float mn = ax > ay ? ay : ax;
    if (mx <= 0.0f) return 0.0f;
    const float a = mn / mx;
    const float s = a * a;
    float r = a * (0.9998660f + s * (-0.3302995f + s * (0.1801410f + s * (-0.0851330f + s * 0.0208351f))));
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    if (y < 0.0f) r = -r;
    return r;
}

/* Two-level float accumulator: long sums (10^6 samples) without double. */
struct Acc {
    float inner = 0.0f, outer = 0.0f;
    uint32_t n = 0;
    void reset() {
        inner = outer = 0.0f;
        n = 0;
    }
    void add(float v) {
        inner += v;
        if ((++n & 255u) == 0u) {
            outer += inner;
            inner = 0.0f;
        }
    }
    float sum() const { return outer + inner; }
};

/* ------------------------------------------------------------------ FFT
 * Radix-2 complex FFT, in place, any power-of-two n <= NMAX, from one
 * quarter-wave sine table of NMAX/4+1 floats (NMAX=1024: 1 KB). ~5 n log2 n
 * flops: a 1024-point transform is ~60-70k cycles. */
template <int NMAX>
class Fft {
    static_assert((NMAX & (NMAX - 1)) == 0 && NMAX >= 16, "NMAX must be a power of two >= 16");

   public:
    Fft() { init(); }
    SIGDET_MS_COLD void init() {
        for (int i = 0; i <= NMAX / 4; ++i) q_[i] = sin_q(kTwoPi * static_cast<float>(i) / static_cast<float>(NMAX));
    }
    /* cos and sin of 2 pi i / NMAX, i in [0, NMAX) */
    void cs(int i, float& c, float& s) const {
        i &= (NMAX - 1);
        const int Q = NMAX / 4;
        int k = i;
        float ss = 1.0f;
        if (k >= NMAX / 2) {
            k = NMAX - k;
            ss = -1.0f;
        }
        if (k <= Q) {
            s = q_[k];
            c = q_[Q - k];
        } else {
            s = q_[NMAX / 2 - k];
            c = -q_[k - Q];
        }
        s *= ss;
    }
    /* cos(2 pi i / n) for a window of length n (n <= NMAX, power of two) */
    float cos_n(int i, int n) const {
        float c, s;
        cs(i * (NMAX / n), c, s);
        return c;
    }
    /* (noclone: one copy; GCC otherwise adds a constant-propagated clone, ~330 bytes, for the same work) */
    __attribute__((noinline, noclone)) void run(cpx* x, int n, bool inverse) const {
        if (n < 2 || n > NMAX || (n & (n - 1))) return;
        bitrev(x, n);
        for (int len = 2; len <= n; len <<= 1) stage(x, n, len, inverse);
    }
    /* run() in pieces (the measure park's locate transforms one piece per
     * DMA buffer, between buffers): the bit reversal, then each butterfly
     * stage len = 2, 4, ... n; the same operations in the same order. */
    void bitrev(cpx* x, int n) const {
        for (int i = 1, j = 0; i < n; ++i) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) {
                const cpx t = x[i];
                x[i] = x[j];
                x[j] = t;
            }
        }
    }
    void stage(cpx* x, int n, int len, bool inverse) const {
        const int step = NMAX / len;
        const int half = len >> 1;
        for (int k = 0; k < half; ++k) {
            float c, s;
            cs(k * step, c, s);
            const cpx w = {c, inverse ? s : -s};
            for (int i = k; i < n; i += len) {
                const cpx v = cmul(x[i + half], w);
                const cpx u = x[i];
                x[i] = cadd(u, v);
                x[i + half] = csub(u, v);
            }
        }
    }

   private:
    float q_[NMAX / 4 + 1];
};

/* ------------------------------------------------------------------ decimation
 * Complex half-band decimator by 2: 31 taps (16 non-zero), Blackman
 * windowed, ~74 dB stop band, pass band to ~0.16 of the input rate. ~40
 * cycles an output. The taps are the same in every stage: the cascade
 * (Decimator) holds one copy. */
class Halfband {
   public:
    static constexpr int kTaps = 31;
    static constexpr int kMid = kTaps / 2;
    SIGDET_MS_COLD static void design(float* h) {
        float sum = 0.0f;
        for (int n = -kMid; n <= kMid; ++n) {
            float v;
            if (n == 0) {
                v = 0.5f;
            } else if ((n & 1) == 0) {
                v = 0.0f;
            } else {
                v = fsin(kPi * static_cast<float>(n) * 0.5f) / (kPi * static_cast<float>(n));
            }
            const float a = kPi * static_cast<float>(n) / static_cast<float>(kMid + 1);
            const float w = 0.42f + 0.5f * fcos(a) + 0.08f * fcos(2.0f * a);
            h[n + kMid] = v * w;
            sum += v * w;
        }
        for (int i = 0; i < kTaps; ++i) h[i] /= sum;
    }
    void reset() {
        std::memset(buf_, 0, sizeof(buf_));
        pos_ = 0;
        odd_ = false;
    }
    bool push(cpx x, cpx& out, const float* h_) {
        buf_[pos_] = x;
        buf_[pos_ + kTaps] = x;
        pos_ = (pos_ + 1) % kTaps;
        odd_ = !odd_;
        if (odd_) return false;
        const cpx* b = buf_ + pos_;
        cpx acc = cscale(b[kMid], h_[kMid]);
        for (int k = 1; k <= kMid; k += 2) {
            const float h = h_[kMid + k];
            acc.re += h * (b[kMid - k].re + b[kMid + k].re);
            acc.im += h * (b[kMid - k].im + b[kMid + k].im);
        }
        out = acc;
        return true;
    }
    /* push() over a block, in place: the outputs to x[0..), their count
     * returned (each output is written after the inputs it is made of were
     * read). The same operations as push(); the taps in locals (they cannot
     * alias the delay line, so they stay in registers). */
    int push_block(cpx* x, int n, const float* h_) {
        float hk[kMid / 2 + 2];
        for (int k = 1, j = 0; k <= kMid; k += 2, ++j) hk[j] = h_[kMid + k];
        const float h0 = h_[kMid];
        int pos = pos_, m = 0;
        bool odd = odd_;
        for (int i = 0; i < n; ++i) {
            const cpx v = x[i];
            buf_[pos] = v;
            buf_[pos + kTaps] = v;
            pos = pos + 1 == kTaps ? 0 : pos + 1;
            odd = !odd;
            if (odd) continue;
            const cpx* b = buf_ + pos;
            cpx acc = cscale(b[kMid], h0);
            for (int k = 1, j = 0; k <= kMid; k += 2, ++j) {
                const float h = hk[j];
                acc.re += h * (b[kMid - k].re + b[kMid + k].re);
                acc.im += h * (b[kMid - k].im + b[kMid + k].im);
            }
            x[m++] = acc;
        }
        pos_ = pos;
        odd_ = odd;
        return m;
    }

   private:
    cpx buf_[2 * kTaps]{};
    int pos_ = 0;
    bool odd_ = false;
};

/* Up to N half-band stages: decimation 2^stages. */
template <int N>
class Decimator {
   public:
    static constexpr int kMaxStages = N;
    Decimator() { Halfband::design(h_); }
    void set_stages(int s) {
        stages_ = clampi(s, 0, kMaxStages);
        for (int i = 0; i < stages_; ++i) hb_[i].reset();
    }
    int stages() const { return stages_; }
    bool push(cpx x, cpx& out) {
        cpx v = x;
        for (int i = 0; i < stages_; ++i) {
            cpx o;
            if (!hb_[i].push(v, o, h_)) return false;
            v = o;
        }
        out = v;
        return true;
    }
    /* push() over a block, in place, stage by stage: the outputs to x[0..),
     * their count returned */
    int push_block(cpx* x, int n) {
        for (int i = 0; i < stages_ && n > 0; ++i) n = hb_[i].push_block(x, n, h_);
        return n;
    }

   private:
    float h_[Halfband::kTaps];
    Halfband hb_[N];
    int stages_ = 0;
};

/* Numerically controlled oscillator, renormalised every 512 samples. */
class Nco {
   public:
    SIGDET_MS_COLD void set(float f_hz, float fs) {
        const float a = -kTwoPi * f_hz / fs;
        step_ = {fcos(a), fsin(a)};
        w_ = {1.0f, 0.0f};
        cnt_ = 0;
        active_ = f_hz != 0.0f;
    }
    /* the oscillator value the last mix() used */
    cpx phase_prev() const { return active_ ? cmulc(w_, step_) : cpx{1.0f, 0.0f}; }
    cpx mix(cpx x) {
        if (!active_) return x;
        const cpx r = cmul(x, w_);
        w_ = cmul(w_, step_);
        if (++cnt_ >= 512) {
            cnt_ = 0;
            const float m = cmag(w_);
            if (m > 0.0f) w_ = cscale(w_, 1.0f / m);
        }
        return r;
    }
    /* x[i] = mix((x[i] - dc) * g) over a block, in place (the same
     * operations as mix() on each sample) */
    void mix_block(cpx* x, int n, cpx dc, float g) {
        if (!active_) {
            for (int i = 0; i < n; ++i) x[i] = cscale({x[i].re - dc.re, x[i].im - dc.im}, g);
            return;
        }
        cpx w = w_;
        const cpx st = step_;
        int cnt = cnt_;
        for (int i = 0; i < n; ++i) {
            x[i] = cmul(cscale({x[i].re - dc.re, x[i].im - dc.im}, g), w);
            w = cmul(w, st);
            if (++cnt >= 512) {
                cnt = 0;
                const float m = cmag(w);
                if (m > 0.0f) w = cscale(w, 1.0f / m);
            }
        }
        w_ = w;
        cnt_ = cnt;
    }

   private:
    cpx w_{1.0f, 0.0f};
    cpx step_{1.0f, 0.0f};
    int cnt_ = 0;
    bool active_ = false;
};

/* Goertzel on a real input: power of one frequency, in Reinsch's form for
 * low frequencies: with lam = 4 sin^2(pi f / fs) = 2 - 2 cos(w), the state
 * is s (the classic s1) and d = s1 - s2, so the coefficient keeps its full
 * relative precision where 2 cos(w) is within an ulp or two of 2 (a 1 kHz
 * tone at a 250 kS/s working rate: one ulp of 2 cos(w) moved it ~0.1 Hz,
 * half a tone bin of a 4 s park). The PC core uses the same form. Plain
 * data (set() before use), so arrays of it can share a union. */
struct Goertzel {
    float lam, s, d;
    SIGDET_MS_COLD void set(float f, float fs) {
        float x = kPi * f / fs; /* sin(x)^2 = sin(|x| folded into [0, pi/2]) ^ 2 */
        x -= kPi * fround(x / kPi);
        const float sn = sin_q(x < 0.0f ? -x : x);
        lam = 4.0f * sn * sn;
        s = d = 0.0f;
    }
    void push(float x) {
        d += x - lam * s; /* s_n - s_{n-1} */
        s += d;
    }
    /* s1^2 + s2^2 - 2 cos(w) s1 s2 = d^2 + lam s1 s2 */
    float power() const { return d * d + lam * s * (s - d); }
    void restart() { s = d = 0.0f; }
};

/* Goertzel integrated incoherently over segments: the frequency resolution
 * is 1/segment, so a grid spaced a fraction of that cannot step over the
 * peak. end_segment() adds the segment's power and restarts (a near-DC bin
 * over a long segment can overflow float: not added). */
struct SegGoertzel {
    Goertzel g;
    float acc;
    SIGDET_MS_COLD void set(float f, float fs) {
        g.set(f, fs);
        acc = 0.0f;
    }
    void push(float x) { g.push(x); }
    void end_segment() {
        const float p = g.power();
        if (std::isfinite(p)) acc += p;
        g.restart();
    }
    float power() const {
        const float p = g.power();
        const float r = acc + (std::isfinite(p) ? p : 0.0f);
        return std::isfinite(r) ? r : 0.0f;
    }
};

/* One input sample into a bank of n Goertzels: push() on each, in one call. A
 * caller built for size (SIGDET_MS_COLD) does not inline push(), so a bank
 * pushed one by one costs a call and a return a Goertzel (~10 of ~20 cycles);
 * x arrives as an argument, so each push's operations are push()'s own (the
 * same fused multiply-subtract on the M4). */
SIGDET_MS_NOINLINE inline void push_bank(Goertzel* g, int n, float x) {
    for (int i = 0; i < n; ++i) g[i].push(x);
}
SIGDET_MS_NOINLINE inline void push_bank(SegGoertzel* g, int n, float x) {
    for (int i = 0; i < n; ++i) g[i].g.push(x);
}

/* ------------------------------------------------------------------ helpers on fixed arrays */

SIGDET_MS_COLD inline void sort_small(float* v, int n) {
    for (int i = 1; i < n; ++i) {
        const float x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            --j;
        }
        v[j + 1] = x;
    }
}

/* k-th smallest (0-based) by quickselect (v is reordered). */
SIGDET_MS_COLD inline float select_kth(float* v, int n, int k) {
    if (n <= 0) return 0.0f;
    k = clampi(k, 0, n - 1);
    int lo = 0, hi = n - 1;
    while (lo < hi) {
        const float pivot = v[(lo + hi) >> 1];
        int i = lo, j = hi;
        while (i <= j) {
            while (v[i] < pivot) ++i;
            while (v[j] > pivot) --j;
            if (i <= j) {
                const float t = v[i];
                v[i] = v[j];
                v[j] = t;
                ++i;
                --j;
            }
        }
        if (k <= j)
            hi = j;
        else if (k >= i)
            lo = i;
        else
            return v[k];
    }
    return v[k];
}

/* Parabolic interpolation of a peak from three values: offset in [-0.5, 0.5]. */
inline float parabolic(float a, float b, float c) {
    const float d = a - 2.0f * b + c;
    if (d >= 0.0f) return 0.0f;
    return clampf(0.5f * (a - c) / d, -0.5f, 0.5f);
}

struct PeakIdx {
    float pos;  /* interpolated index */
    float val;  /* value at the peak */
    float prom; /* value / higher of the two flanking minima */
};

/* Local maxima of v[lo..hi) with v >= min_val and prominence >= min_prom
 * (flanking minima searched up to reach indices or to a higher value), at
 * least min_sep apart (the stronger kept). Strongest first. */
SIGDET_MS_COLD inline int find_peaks(const float* v, int lo, int hi, float min_val, float min_prom, int min_sep, int reach, PeakIdx* out, int max_out) {
    int n = 0;
    for (int k = lo + 1; k < hi - 1; ++k) {
        const float x = v[k];
        if (x < min_val || x <= v[k - 1] || x < v[k + 1]) continue;
        float ml = x, mr = x;
        for (int j = k - 1; j >= lo && j >= k - reach; --j) {
            if (v[j] > x) break;
            if (v[j] < ml) ml = v[j];
        }
        for (int j = k + 1; j < hi && j <= k + reach; ++j) {
            if (v[j] > x) break;
            if (v[j] < mr) mr = v[j];
        }
        const float base = ml > mr ? ml : mr;
        const float prom = base > 0.0f ? x / base : 1e9f;
        if (prom < min_prom) continue;
        const float off = (v[k - 1] > 0.0f && v[k + 1] > 0.0f && x > 0.0f)
                              ? parabolic(flog2(v[k - 1]), flog2(x), flog2(v[k + 1]))
                              : parabolic(v[k - 1], x, v[k + 1]);
        PeakIdx p{static_cast<float>(k) + off, x, prom};
        bool merged = false;
        for (int i = 0; i < n; ++i) {
            if (std::fabs(out[i].pos - p.pos) < static_cast<float>(min_sep)) {
                if (p.val > out[i].val) out[i] = p;
                merged = true;
                break;
            }
        }
        if (merged) continue;
        if (n < max_out) {
            out[n++] = p;
        } else {
            int w = 0;
            for (int i = 1; i < n; ++i)
                if (out[i].val < out[w].val) w = i;
            if (p.val > out[w].val) out[w] = p;
        }
    }
    for (int i = 1; i < n; ++i) {
        const PeakIdx x = out[i];
        int j = i - 1;
        while (j >= 0 && out[j].val < x.val) {
            out[j + 1] = out[j];
            --j;
        }
        out[j + 1] = x;
    }
    return n;
}

}  // namespace ms
}  // namespace sigdet

#endif /*__SIGDET_MS_DSP_HPP__*/
