/*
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

/* Synthetic signals for the OFDM park tests (sigdet_lte_test.cpp), generated
 * to the standards at 30.72 Msps and brought to the park's rate through the
 * HackRF Pro gateware's own half-band chain (hackrf/firmware/fpga/top/
 * standard.py: hbfir4, hbfir3, hbfir2, hbfir1 at decimation 16), then 8-bit.
 *  - LTE downlink (36.211): normal CP, FDD (PSS in the last symbol of slots 0
 *    and 10, SSS before it) or TDD configuration 1 (PSS in the third symbol
 *    of subframes 1 and 6, SSS in the last symbol of slots 1 and 11, uplink
 *    subframes empty), QPSK on the other resource elements at a load, the
 *    cell reference symbols always on; 1.4..20 MHz.
 *  - LTE uplink-like: the downlink without PSS / SSS (the same CP).
 *  - NR (38.211): 15 / 30 / 60 kHz subcarriers, normal CP, random QPSK, and
 *    optionally an SS block at the carrier centre (PSS m-sequence) every
 *    5 or 20 ms.
 *  - 802.11a/g OFDM bursts (64 / 20 Msps, L-STF, L-LTF, data), GFSK bursts
 *    (DECT 1.152 Mb/s, BLE 1 Mb/s), a CW carrier, gated carriers and pulse
 *    trains, noise. */

#ifndef __SIGDET_OFDM_SYNTH_HPP__
#define __SIGDET_OFDM_SYNTH_HPP__

#include <cmath>
#include <complex>
#include <cstdint>
#include <vector>

namespace synth {

using cd = std::complex<double>;
constexpr double kPi = 3.141592653589793238463;
constexpr double kFsGen = 30.72e6;

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed)
        : s{seed * 0x9E3779B97F4A7C15ull + 7} {}
    uint32_t operator()() {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return static_cast<uint32_t>((s * 0x2545F4914F6CDD1Dull) >> 32);
    }
    double uniform() { return ((*this)() + 0.5) / 4294967296.0; }
    double normal() {
        const double u1 = uniform(), u2 = uniform();
        return std::sqrt(-2 * std::log(u1)) * std::cos(2 * kPi * u2);
    }
    cd cnormal(double sigma) { return cd{normal(), normal()} * (sigma / std::sqrt(2.0)); }
    cd qpsk() { return cd{((*this)() & 1) ? 1.0 : -1.0, ((*this)() & 2) ? 1.0 : -1.0} / std::sqrt(2.0); }
};

/* in place, radix 2; inverse without 1/n */
inline void fft(std::vector<cd>& x, bool inverse) {
    const size_t n = x.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double a = 2 * kPi / static_cast<double>(len) * (inverse ? 1 : -1);
        const cd wl{std::cos(a), std::sin(a)};
        for (size_t i = 0; i < n; i += len) {
            cd w{1, 0};
            for (size_t k = 0; k < len / 2; ++k) {
                const cd u = x[i + k], v = x[i + k + len / 2] * w;
                x[i + k] = u + v;
                x[i + k + len / 2] = u - v;
                w *= wl;
            }
        }
    }
}

/* one OFDM symbol: subcarrier values (index k, -n/2 < k < n/2) to n samples + cp */
inline void ofdm_symbol(std::vector<cd>& out, const std::vector<std::pair<int, cd>>& sc, size_t n, size_t cp) {
    std::vector<cd> x(n);
    for (const auto& p : sc) x[(static_cast<long>(n) + p.first) % static_cast<long>(n)] += p.second;
    fft(x, true);
    for (size_t i = 0; i < cp; i++) out.push_back(x[n - cp + i]);
    for (size_t i = 0; i < n; i++) out.push_back(x[i]);
}

/* LTE PSS d_u(n), n = 0..61, root u */
inline cd zc(int u, int n) {
    const int m = n < 31 ? n * (n + 1) : (n + 1) * (n + 2);
    const double a = -kPi * u * m / 63.0;
    return cd{std::cos(a), std::sin(a)};
}
inline int lte_root(int nid2) { return nid2 == 0 ? 25 : (nid2 == 1 ? 29 : 34); }

struct LteParams {
    int nrb = 50;       /* 6, 15, 25, 50, 75, 100 */
    int nid2 = 0;       /* PSS root index */
    bool tdd = false;   /* configuration 1 */
    bool sync = true;   /* PSS / SSS present (false: uplink-like, same CP) */
    double load = 0.5;  /* share of the data resource blocks in use */
    double ms = 21.0;   /* length generated (two frames + a bit) */
};

/* 30.72 Msps, unit mean power per resource element in use */
inline std::vector<cd> lte(const LteParams& p, Rng& rng) {
    std::vector<cd> out;
    const size_t n = 2048;
    const int half = 6 * p.nrb;
    std::vector<int> sss0(62), sss1(62);
    for (int i = 0; i < 62; i++) {
        sss0[i] = (rng() & 1) ? 1 : -1;
        sss1[i] = (rng() & 1) ? 1 : -1;
    }
    const int slots = static_cast<int>(p.ms / 0.5) + 1;
    std::vector<bool> rb_on(p.nrb);
    for (int s = 0; s < slots; s++) {
        const int slot = s % 20, sf = slot / 2;
        /* TDD configuration 1: D S U U D D S U U D; the special subframes' second slot empty */
        bool dl = true;
        if (p.tdd) {
            static const char cfg[11] = "DSUUDDSUUD";
            dl = cfg[sf] == 'D' || (cfg[sf] == 'S' && (slot & 1) == 0);
        }
        for (int r = 0; r < p.nrb; r++) rb_on[r] = rng.uniform() < p.load;
        for (int l = 0; l < 7; l++) {
            const size_t cp = l == 0 ? 160 : 144;
            std::vector<std::pair<int, cd>> sc;
            if (dl) {
                bool pss = false, sss = false;
                if (p.sync) {
                    if (!p.tdd) {
                        pss = (slot == 0 || slot == 10) && l == 6;
                        sss = (slot == 0 || slot == 10) && l == 5;
                    } else {
                        pss = (slot == 2 || slot == 12) && l == 2;
                        sss = (slot == 1 || slot == 11) && l == 6;
                    }
                }
                for (int k = -half; k <= half; k++) {
                    if (k == 0) continue;
                    const int ak = k < 0 ? -k : k;
                    if ((pss || sss) && ak <= 36) {
                        if (ak <= 31) {
                            const int idx = k < 0 ? k + 31 : k + 30;
                            if (pss) sc.push_back({k, zc(lte_root(p.nid2), idx)});
                            else sc.push_back({k, cd{static_cast<double>((slot < 10 ? sss0 : sss1)[idx]), 0.0}});
                        }
                        continue;
                    }
                    const bool crs = (l == 0 || l == 4) && ((k + 3 * half) % 6 == 0);
                    const int rb = (k + half - (k > 0 ? 1 : 0)) / 12;
                    if (crs || (rb >= 0 && rb < p.nrb && rb_on[rb])) sc.push_back({k, rng.qpsk()});
                }
            }
            ofdm_symbol(out, sc, n, cp);
        }
    }
    return out;
}

/* NR, numerology mu (0: 15, 1: 30, 2: 60 kHz), nrb RBs of its numerology; ssb: an SS block's PSS at the centre every ssb_ms (0: none) */
struct NrParams {
    int mu = 1;
    int nrb = 51;
    double load = 0.6;
    double ssb_ms = 0;
    int nid2 = 0;
    double ms = 21.0;
};
inline int nr_pss(int nid2, int n) {
    static int x[127];
    static bool made = false;
    if (!made) {
        int v[7] = {0, 1, 1, 0, 1, 1, 1}; /* x(0..6) */
        for (int i = 0; i < 7; i++) x[i] = v[i];
        for (int i = 0; i + 7 < 127; i++) x[i + 7] = (x[i + 4] + x[i]) % 2;
        made = true;
    }
    return 1 - 2 * x[(n + 43 * nid2) % 127];
}
inline std::vector<cd> nr(const NrParams& p, Rng& rng) {
    std::vector<cd> out;
    const size_t n = 2048 >> p.mu;
    const int sym_per_half_ms = 7 << p.mu;
    const int half = 6 * p.nrb;
    const int total = static_cast<int>(p.ms / 0.5 + 1) * sym_per_half_ms;
    const double sym_ms = 0.5 / sym_per_half_ms;
    for (int s = 0; s < total; s++) {
        const int l = s % sym_per_half_ms;
        const size_t cp = (144 >> p.mu) + (l == 0 ? 16 : 0);
        const double t_ms = s * sym_ms;
        bool ssb_pss = false;
        if (p.ssb_ms > 0) {
            const double in = std::fmod(t_ms, p.ssb_ms);
            /* case A / C: PSS in symbol 2 of the burst's first slot */
            const int sym_in = static_cast<int>(in / sym_ms + 0.5);
            ssb_pss = sym_in == 2;
        }
        std::vector<std::pair<int, cd>> sc;
        for (int k = -half; k < half; k++) {
            if (ssb_pss && k >= -120 && k < 120) { /* the SS block's PSS symbol: 127 subcarriers, the rest of its 240 empty */
                if (k >= -63 && k <= 63) sc.push_back({k, cd{static_cast<double>(nr_pss(p.nid2, k + 63)), 0.0}});
                continue;
            }
            if (rng.uniform() < p.load) sc.push_back({k, rng.qpsk()});
        }
        ofdm_symbol(out, sc, n, cp);
    }
    return out;
}

/* NR SSS d_SSS(n), n = 0..126 (38.211 7.4.2.3) */
inline int nr_sss(int nid1, int nid2, int n) {
    static int x0[127], x1[127];
    static bool made = false;
    if (!made) {
        for (int i = 0; i < 7; i++) x0[i] = x1[i] = i == 0 ? 1 : 0;
        for (int i = 0; i + 7 < 127; i++) {
            x0[i + 7] = (x0[i + 4] + x0[i]) % 2;
            x1[i + 7] = (x1[i + 1] + x1[i]) % 2;
        }
        made = true;
    }
    const int m0 = 15 * (nid1 / 112) + 5 * nid2, m1 = nid1 % 112;
    return (1 - 2 * x0[(n + m0) % 127]) * (1 - 2 * x1[(n + m1) % 127]);
}

/* NR downlink with SS bursts to 38.211 / 38.213: numerology mu (0: 15, 1: 30 kHz), normal CP (the long CP every
 * 0.5 ms), nrb RBs centred at 0 Hz (subcarrier k at k x SCS, k = -6 nrb .. 6 nrb - 1). The SS block: 240
 * subcarriers around SS_REF = ss_k x SCS (its subcarrier 120); symbol 0 the PSS on 56..182 (the rest empty),
 * symbol 1 PBCH, symbol 2 the SSS on 56..182 with PBCH on 0..47 / 192..239 (48..55, 183..191 empty), symbol 3
 * PBCH (QPSK, its DM-RS included). Bursts every period_ms from t_burst_ms (a half frame's start), the blocks
 * of nssb candidate positions in use: case A (mu 0) and C (mu 1) {2, 8} + 14 n, case B (mu 1, case_b) {4, 8,
 * 16, 20} + 28 n. The other resource elements carry QPSK at load (0: the SS bursts alone). */
struct NrSsbParams {
    int mu = 0;
    int nrb = 52;
    double load = 0.5;
    int ss_k = 0;           /* SS_REF's subcarrier (of mu) from the carrier centre */
    int nid1 = 17, nid2 = 0;
    double period_ms = 20;  /* 0: no SS blocks */
    double t_burst_ms = 0;  /* the first burst's half-frame start */
    int nssb = 4;           /* positions in use, from the first */
    bool case_b = false;
    double ms = 21.0;
};
inline std::vector<cd> nr_ssb(const NrSsbParams& p, Rng& rng) {
    std::vector<cd> out;
    const size_t n = 2048 >> p.mu;
    const int per_half_ms = 7 << p.mu;            /* symbols in 0.5 ms */
    const int per_half_frame = 10 * per_half_ms;  /* symbols in 5 ms */
    const int half = 6 * p.nrb;
    const int total = static_cast<int>(p.ms / 0.5 + 1) * per_half_ms;
    /* the SS block's first symbols in a half frame */
    std::vector<int> first;
    for (int k = 0; k < 4 && static_cast<int>(first.size()) < p.nssb; k++) {
        if (p.case_b) {
            for (int s : {4, 8, 16, 20})
                if (static_cast<int>(first.size()) < p.nssb) first.push_back(s + 28 * k);
        } else {
            for (int s : {2, 8})
                if (static_cast<int>(first.size()) < p.nssb) first.push_back(s + 14 * k);
        }
    }
    const int sym_burst0 = static_cast<int>(std::lround(p.t_burst_ms / 0.5)) * per_half_ms;
    const int sym_period = static_cast<int>(std::lround(p.period_ms / 0.5)) * per_half_ms;
    for (int s = 0; s < total; s++) {
        const int l = s % per_half_ms;
        const size_t cp = (144 >> p.mu) + (l == 0 ? 16 : 0);
        int ssb_sym = -1; /* 0..3 inside an SS block */
        if (p.period_ms > 0 && s >= sym_burst0) {
            const int in = (s - sym_burst0) % sym_period;
            if (in < per_half_frame)
                for (int f : first)
                    if (in >= f && in < f + 4) ssb_sym = in - f;
        }
        std::vector<std::pair<int, cd>> sc;
        const int ssb_lo = p.ss_k - 120; /* the SS block's subcarrier 0 */
        for (int k = -half; k < half; k++) {
            const int i = k - ssb_lo;
            if (ssb_sym >= 0 && i >= 0 && i < 240) {
                if (ssb_sym == 0) {
                    if (i >= 56 && i <= 182) sc.push_back({k, cd{static_cast<double>(nr_pss(p.nid2, i - 56)), 0.0}});
                } else if (ssb_sym == 2) {
                    if (i >= 56 && i <= 182) sc.push_back({k, cd{static_cast<double>(nr_sss(p.nid1, p.nid2, i - 56)), 0.0}});
                    else if (i < 48 || i > 191) sc.push_back({k, rng.qpsk()});
                } else {
                    sc.push_back({k, rng.qpsk()});
                }
                continue;
            }
            if (p.load > 0 && rng.uniform() < p.load) sc.push_back({k, rng.qpsk()});
        }
        ofdm_symbol(out, sc, n, cp);
    }
    return out;
}

/* windowed-sinc resampler: x at fs_in to fs_out, low-pass at cutoff (Hz) */
inline std::vector<cd> resample(const std::vector<cd>& x, double fs_in, double fs_out, double cutoff, int half_taps = 48) {
    std::vector<cd> y;
    const double ratio = fs_in / fs_out;
    const double fc = cutoff / fs_in;
    const size_t nout = static_cast<size_t>(static_cast<double>(x.size()) / ratio);
    y.reserve(nout);
    for (size_t i = 0; i < nout; i++) {
        const double t = static_cast<double>(i) * ratio;
        const long c = static_cast<long>(std::floor(t));
        cd acc{0, 0};
        double g = 0;
        for (long k = c - half_taps + 1; k <= c + half_taps; k++) {
            if (k < 0 || k >= static_cast<long>(x.size())) continue;
            const double d = t - static_cast<double>(k);
            const double s = std::fabs(d) < 1e-12 ? 2 * fc : std::sin(2 * kPi * fc * d) / (kPi * d);
            const double w = 0.42 + 0.5 * std::cos(kPi * d / half_taps) + 0.08 * std::cos(2 * kPi * d / half_taps);
            acc += x[static_cast<size_t>(k)] * (s * w);
            g += s * w;
        }
        y.push_back(g != 0 ? acc / g : acc);
    }
    return y;
}

/* the gateware's half-band decimator (taps / scale) */
inline std::vector<cd> halfband(const std::vector<cd>& x, const std::vector<int>& taps, double scale) {
    std::vector<cd> y;
    const size_t L = taps.size();
    for (size_t i = 0; i + L <= x.size(); i += 2) {
        cd acc{0, 0};
        for (size_t k = 0; k < L; k++)
            if (taps[k]) acc += x[i + k] * static_cast<double>(taps[k]);
        y.push_back(acc / scale);
    }
    return y;
}
/* 30.72 -> 1.92 Msps: hbfir4, hbfir3, hbfir2, hbfir1 (standard.py) */
inline std::vector<cd> fpga_to_192(const std::vector<cd>& x) {
    static const std::vector<int> h4{-8, 0, 72, 128, 72, 0, -8};
    static const std::vector<int> h3{-9, 0, 73, 128, 73, 0, -9};
    static const std::vector<int> h2{3, 0, -16, 0, 77, 128, 77, 0, -16, 0, 3};
    static const std::vector<int> h1{-2, 0, 7, 0, -18, 0, 41, 0, -92, 0, 320, 512, 320, 0, -92, 0, 41, 0, -18, 0, 7, 0, -2};
    auto a = halfband(x, h4, 256);
    auto b = halfband(a, h3, 256);
    auto c = halfband(b, h2, 256);
    return halfband(c, h1, 1024);
}

/* frequency shift by f (Hz) at fs */
inline void shift(std::vector<cd>& x, double f, double fs, double phase0 = 0) {
    for (size_t i = 0; i < x.size(); i++) {
        const double a = 2 * kPi * f * static_cast<double>(i) / fs + phase0;
        x[i] *= cd{std::cos(a), std::sin(a)};
    }
}
inline double mean_power(const std::vector<cd>& x) {
    double s = 0;
    for (const auto& v : x) s += std::norm(v);
    return x.empty() ? 0 : s / static_cast<double>(x.size());
}
inline void scale(std::vector<cd>& x, double g) {
    for (auto& v : x) v *= g;
}
inline void add_noise(std::vector<cd>& x, double power, Rng& rng) {
    const double s = std::sqrt(power);
    for (auto& v : x) v += rng.cnormal(s);
}

/* to int8 IQ: rms target (LSB) for the whole, clipped at the rails */
inline std::vector<int8_t> to_int8(const std::vector<cd>& x, double rms, Rng& rng) {
    const double p = mean_power(x);
    const double g = p > 0 ? rms / std::sqrt(p) : 1;
    std::vector<int8_t> out(2 * x.size());
    auto q = [&](double v) {
        long r = std::lround(v * g + (rng.uniform() - 0.5) * 0.0);
        if (r > 127) r = 127;
        if (r < -128) r = -128;
        return static_cast<int8_t>(r);
    };
    for (size_t i = 0; i < x.size(); i++) {
        out[2 * i] = q(x[i].real());
        out[2 * i + 1] = q(x[i].imag());
    }
    return out;
}

/* a burst signal at 30.72 Msps built from a generator at its own rate */
inline std::vector<cd> wifi_ofdm(double ms, double duty, Rng& rng) {
    /* 802.11a/g at 20 Msps: L-STF (10 x 16), L-LTF (32 + 2 x 64), then data symbols (16 + 64) */
    std::vector<cd> x;
    const size_t total = static_cast<size_t>(ms * 20000.0);
    static const int stf_k[12] = {-24, -20, -16, -12, -8, -4, 4, 8, 12, 16, 20, 24};
    while (x.size() < total) {
        const size_t nsym = 10 + rng() % 120;
        std::vector<cd> f(64);
        for (int k : stf_k) f[(64 + k) % 64] = cd{(rng() & 1) ? 1.0 : -1.0, (rng() & 1) ? 1.0 : -1.0} * std::sqrt(13.0 / 6.0);
        fft(f, true);
        for (int r = 0; r < 10; r++)
            for (int i = 0; i < 16; i++) x.push_back(f[i] / 8.0);
        std::vector<cd> l(64);
        for (int k = -26; k <= 26; k++)
            if (k) l[(64 + k) % 64] = cd{(rng() & 1) ? 1.0 : -1.0, 0};
        fft(l, true);
        for (int i = 0; i < 32; i++) x.push_back(l[32 + i] / 8.0);
        for (int r = 0; r < 2; r++)
            for (int i = 0; i < 64; i++) x.push_back(l[i] / 8.0);
        for (size_t s = 0; s < nsym; s++) {
            std::vector<cd> d(64);
            for (int k = -26; k <= 26; k++)
                if (k) d[(64 + k) % 64] = rng.qpsk();
            fft(d, true);
            for (int i = 0; i < 16; i++) x.push_back(d[48 + i] / 8.0);
            for (int i = 0; i < 64; i++) x.push_back(d[i] / 8.0);
        }
        const size_t burst = 320 + nsym * 80;
        const size_t gap = static_cast<size_t>(static_cast<double>(burst) * (1.0 / duty - 1.0) * (0.5 + rng.uniform()));
        x.insert(x.end(), gap, cd{0, 0});
    }
    return resample(x, 20e6, kFsGen, 9.5e6, 32);
}

/* GFSK bursts: rate (b/s), modulation index h, BT 0.5, bits a burst, one burst every period_s */
inline std::vector<cd> gfsk_bursts(double ms, double rate, double h, int bits, double period_s, Rng& rng) {
    const double fs = kFsGen;
    const size_t total = static_cast<size_t>(ms * fs / 1000.0);
    std::vector<cd> x(total);
    const double spb = fs / rate;
    const double sigma = std::sqrt(std::log(2.0)) / (2 * kPi * 0.5) * spb; /* BT 0.5 */
    const int kh = static_cast<int>(3 * sigma) + 1;
    std::vector<double> g(2 * kh + 1);
    double gs = 0;
    for (int i = -kh; i <= kh; i++) gs += (g[i + kh] = std::exp(-0.5 * (i / sigma) * (i / sigma)));
    for (auto& v : g) v /= gs;
    const double fdev = h * rate / 2;
    double t0 = rng.uniform() * period_s * fs;
    while (t0 < static_cast<double>(total)) {
        const size_t len = static_cast<size_t>(bits * spb);
        std::vector<double> nrz(len + 2 * kh, 0.0);
        int b = 1;
        for (size_t i = 0; i < len; i++) {
            if (static_cast<size_t>(i / spb) != static_cast<size_t>((i == 0 ? 1e9 : (i - 1) / spb))) b = (rng() & 1) ? 1 : -1;
            nrz[i + kh] = b;
        }
        double ph = rng.uniform() * 2 * kPi;
        for (size_t i = 0; i < len + 2 * kh; i++) {
            double fr = 0;
            for (int k = -kh; k <= kh; k++) {
                const long j = static_cast<long>(i) + k;
                if (j >= 0 && j < static_cast<long>(nrz.size())) fr += nrz[static_cast<size_t>(j)] * g[k + kh];
            }
            ph += 2 * kPi * fdev * fr / fs;
            const size_t at = static_cast<size_t>(t0) + i;
            if (at < total && i >= static_cast<size_t>(kh) && i < len + kh) x[at] = cd{std::cos(ph), std::sin(ph)};
        }
        t0 += period_s * fs;
    }
    return x;
}

/* carrier gated on for on_s every period_s (on_s small: a pulse train) */
inline std::vector<cd> gated(double ms, double on_s, double period_s, double f, Rng& rng) {
    const size_t total = static_cast<size_t>(ms * kFsGen / 1000.0);
    std::vector<cd> x(total);
    const double off = rng.uniform() * period_s;
    for (size_t i = 0; i < total; i++) {
        const double t = static_cast<double>(i) / kFsGen + off;
        if (std::fmod(t, period_s) < on_s) {
            const double a = 2 * kPi * f * static_cast<double>(i) / kFsGen;
            x[i] = cd{std::cos(a), std::sin(a)};
        }
    }
    return x;
}

/* a multipath channel at 30.72 Msps: up to 3 echoes within max_us, each 3..12 dB down, random phase */
inline std::vector<cd> multipath(const std::vector<cd>& x, double max_us, Rng& rng) {
    std::vector<cd> y(x);
    const int n = 1 + static_cast<int>(rng() % 3);
    for (int e = 0; e < n; e++) {
        const size_t d = 1 + static_cast<size_t>(rng.uniform() * max_us * 30.72);
        const double a = std::pow(10.0, -(3 + 9 * rng.uniform()) / 20);
        const double ph = rng.uniform() * 2 * kPi;
        const cd g{a * std::cos(ph), a * std::sin(ph)};
        for (size_t i = d; i < x.size(); i++) y[i] += x[i - d] * g;
    }
    return y;
}

/* ------------------------------------------------------------ 802.11a/g at 20 Msps, to the standard */
inline const int* wifi_ltf() {
    static const int l[53] = {1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1, 1, 1, 1, 0,
                              1, -1, -1, 1, 1, -1, 1, -1, 1, -1, -1, -1, -1, -1, 1, 1, -1, -1, 1, -1, 1, -1, 1, 1, 1, 1};
    return l;
}
inline const int* wifi_data_sc() {
    static const int sc[48] = {-26, -25, -24, -23, -22, -20, -19, -18, -17, -16, -15, -14, -13, -12, -11, -10, -9, -8, -6, -5, -4, -3, -2, -1,
                               1, 2, 3, 4, 5, 6, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 22, 23, 24, 25, 26};
    return sc;
}
/* the SIGNAL field (24 bits, bit 0 first): rate code R1..R4 (R1 first), reserved 0, LENGTH (LSB first), parity, tail */
inline std::vector<int> lsig_bits(int r1r2r3r4, int length) {
    std::vector<int> b(24, 0);
    for (int i = 0; i < 4; i++) b[i] = (r1r2r3r4 >> (3 - i)) & 1;
    for (int i = 0; i < 12; i++) b[5 + i] = (length >> i) & 1;
    int p = 0;
    for (int i = 0; i < 17; i++) p ^= b[i];
    b[17] = p;
    return b;
}
inline std::vector<int> conv_encode(const std::vector<int>& bits) {
    std::vector<int> out;
    unsigned reg = 0;
    for (int x : bits) {
        reg = ((reg << 1) | static_cast<unsigned>(x)) & 0x7F;
        out.push_back(__builtin_parity(reg & 0x6D));
        out.push_back(__builtin_parity(reg & 0x4F));
    }
    return out;
}
/* one burst: STF, LTF, SIGNAL, then nsym QPSK data symbols; amplitude per subcarrier 1 */
inline std::vector<cd> wifi_burst(int r1r2r3r4, int length, int nsym, Rng& rng, bool corrupt_sig = false) {
    std::vector<cd> x;
    std::vector<cd> f(64);
    static const int stf_k[12] = {-24, -20, -16, -12, -8, -4, 4, 8, 12, 16, 20, 24};
    static const int stf_s[12] = {1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1}; /* (1+j) signs of S_k */
    for (int i = 0; i < 12; i++) f[(64 + stf_k[i]) % 64] = cd{1.0, 1.0} * static_cast<double>(stf_s[i]) * std::sqrt(13.0 / 6.0) / std::sqrt(2.0) * std::sqrt(2.0) / std::sqrt(2.0);
    fft(f, true);
    for (int r = 0; r < 10; r++)
        for (int i = 0; i < 16; i++) x.push_back(f[i] / 8.0);
    std::vector<cd> l(64);
    for (int k = -26; k <= 26; k++) l[(64 + k) % 64] = cd{static_cast<double>(wifi_ltf()[k + 26]), 0};
    fft(l, true);
    for (int i = 0; i < 32; i++) x.push_back(l[32 + i] / 8.0);
    for (int r = 0; r < 2; r++)
        for (int i = 0; i < 64; i++) x.push_back(l[i] / 8.0);
    /* SIGNAL: encode, interleave (coded bit k to 3 (k mod 16) + k / 16), BPSK, pilots +1 +1 +1 -1 */
    auto coded = conv_encode(lsig_bits(r1r2r3r4, length));
    if (corrupt_sig)
        for (int k = 0; k < 48; k++) coded[k] = static_cast<int>(rng() & 1);
    std::vector<int> il(48);
    for (int k = 0; k < 48; k++) il[3 * (k % 16) + k / 16] = coded[k];
    std::vector<cd> sg(64);
    for (int i = 0; i < 48; i++) sg[(64 + wifi_data_sc()[i]) % 64] = cd{il[i] ? 1.0 : -1.0, 0};
    sg[(64 - 21) % 64] = 1;
    sg[(64 - 7) % 64] = 1;
    sg[7] = 1;
    sg[21] = -1;
    fft(sg, true);
    for (int i = 0; i < 16; i++) x.push_back(sg[48 + i] / 8.0);
    for (int i = 0; i < 64; i++) x.push_back(sg[i] / 8.0);
    for (int s2 = 0; s2 < nsym; s2++) {
        std::vector<cd> d(64);
        for (int k = -26; k <= 26; k++)
            if (k) d[(64 + k) % 64] = rng.qpsk();
        fft(d, true);
        for (int i = 0; i < 16; i++) x.push_back(d[48 + i] / 8.0);
        for (int i = 0; i < 64; i++) x.push_back(d[i] / 8.0);
    }
    return x;
}
/* bursts at 20 Msps with gaps (duty), legal rates and lengths */
inline std::vector<cd> wifi_stream(double ms, double duty, Rng& rng, bool corrupt_sig = false) {
    static const int codes[8] = {0b1101, 0b1111, 0b0101, 0b0111, 0b1001, 0b1011, 0b0001, 0b0011};
    std::vector<cd> x;
    const size_t total = static_cast<size_t>(ms * 20000.0);
    x.insert(x.end(), static_cast<size_t>(rng.uniform() * 4000) + 200, cd{0, 0});
    while (x.size() < total) {
        const int nsym = 4 + static_cast<int>(rng() % 60);
        const auto b = wifi_burst(codes[rng() % 8], 1 + static_cast<int>(rng() % 1500), nsym, rng, corrupt_sig);
        x.insert(x.end(), b.begin(), b.end());
        const size_t gap = static_cast<size_t>(static_cast<double>(b.size()) * (1.0 / duty - 1.0) * (0.5 + rng.uniform())) + 400;
        x.insert(x.end(), gap, cd{0, 0});
    }
    x.resize(total);
    return x;
}
/* 802.11b DSSS 1 Mb/s: DBPSK Barker 11 at 11 Mchip/s, as 20 Msps */
inline std::vector<cd> dsss_stream(double ms, Rng& rng) {
    static const int barker[11] = {1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1};
    const size_t total = static_cast<size_t>(ms * 20000.0);
    std::vector<cd> chips;
    int ph = 1;
    while (chips.size() < total * 11 / 20 + 64) {
        if (rng() & 1) ph = -ph;
        for (int c : barker) chips.push_back(cd{static_cast<double>(c * ph), 0});
    }
    auto y = resample(chips, 11e6, 20e6, 9e6, 24);
    y.resize(total);
    return y;
}

}  // namespace synth

#endif
