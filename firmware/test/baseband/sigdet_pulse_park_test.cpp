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

/* Host tests of the Signature Detect pulse park (sigdet_pulse.hpp), synthetic:
 * Mode S replies (DF17 / DF11 with their parity, DF4 unchecked), SSR mode A / C
 * and Mode S interrogations, DME pairs, a radar train, and what must not count
 * (noise, a gated carrier of tens of us, a CW carrier). Pulses are built at
 * 16x the sample rate with 50 ns rise and fall, low-pass filtered to about
 * +-2 MHz (a 4 Msps channel) and sampled at 4 Msps with a random phase. */

#include "sigdet_pulse_park.hpp"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>

namespace {

constexpr double kPi = 3.141592653589793238463;
constexpr int kFine = 16;
using cplx = std::complex<double>;
using sigdet::pulse::Analyser;

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed)
        : s{seed * 0x9E3779B97F4A7C15ull + 1} {}
    uint32_t operator()() {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return static_cast<uint32_t>((s * 0x2545F4914F6CDD1Dull) >> 32);
    }
    double uniform() { return ((*this)() + 0.5) / 4294967296.0; }
    double normal(double sigma) {
        const double u1 = uniform(), u2 = uniform();
        return sigma * std::sqrt(-2 * std::log(u1)) * std::cos(2 * kPi * u2);
    }
};

/* An envelope on the fine grid (64 per us), then the channel and the samples. */
struct Scene {
    std::vector<double> env; /* amplitude, fine grid */
    explicit Scene(double us)
        : env(static_cast<size_t>(us * 4 * kFine), 0.0) {}
    void pulse(double t_us, double w_us, double amp) {
        const long a = std::lround(t_us * 4 * kFine), b = std::lround((t_us + w_us) * 4 * kFine);
        for (long i = std::max(0L, a); i < b && i < static_cast<long>(env.size()); i++) env[i] = std::max(env[i], amp);
    }
    /* Gaussian pulse, half-amplitude width w_us centred at c_us */
    void gauss(double c_us, double w_us, double amp) {
        const double sig = w_us / 2.3548;
        const long lo = std::lround((c_us - 3 * w_us) * 4 * kFine), hi = std::lround((c_us + 3 * w_us) * 4 * kFine);
        for (long i = std::max(0L, lo); i < hi && i < static_cast<long>(env.size()); i++) {
            const double t = i / (4.0 * kFine) - c_us;
            env[i] = std::max(env[i], amp * std::exp(-t * t / (2 * sig * sig)));
        }
    }
    std::vector<int8_t> render(Rng& r, double noise, double cw = 0) const {
        /* 2 MHz-ish low pass: a 0.25 us boxcar twice on the fine grid */
        std::vector<double> a(env.size()), b(env.size());
        const int L = kFine;
        double acc = 0;
        for (size_t i = 0; i < env.size(); i++) {
            acc += env[i] - (i >= static_cast<size_t>(L) ? env[i - L] : 0);
            a[i] = acc / L;
        }
        acc = 0;
        for (size_t i = 0; i < env.size(); i++) {
            acc += a[i] - (i >= static_cast<size_t>(L) ? a[i - L] : 0);
            b[i] = acc / L;
        }
        const size_t ph = r() % kFine;
        std::vector<int8_t> iq;
        double phase = 0;
        for (size_t i = ph; i < b.size(); i += kFine) {
            phase += 0.37;
            const cplx v = std::polar(b[i], phase) + cplx{r.normal(noise), r.normal(noise)} + std::polar(cw, 0.1 * i);
            iq.push_back(static_cast<int8_t>(std::max(-128.0, std::min(127.0, std::round(v.real())))));
            iq.push_back(static_cast<int8_t>(std::max(-128.0, std::min(127.0, std::round(v.imag())))));
        }
        return iq;
    }
};

std::vector<int> frame_bits(uint32_t df, Rng& r, bool good, uint32_t overlay = 0) {
    const int n = df >= 16 ? 112 : 56;
    std::vector<uint8_t> by(n / 8, 0);
    by[0] = static_cast<uint8_t>(df << 3 | (r() & 7));
    for (int i = 1; i < n / 8 - 3; i++) by[i] = static_cast<uint8_t>(r());
    const uint32_t rem = sigdet::pulse::modes_parity(by.data(), n - 24);
    const uint32_t par = (rem ^ overlay ^ (good ? 0 : 0x5A5A5A)) & 0xFFFFFF;
    by[n / 8 - 3] = static_cast<uint8_t>(par >> 16);
    by[n / 8 - 2] = static_cast<uint8_t>(par >> 8);
    by[n / 8 - 1] = static_cast<uint8_t>(par);
    std::vector<int> bits;
    for (int i = 0; i < n; i++) bits.push_back((by[i / 8] >> (7 - i % 8)) & 1);
    return bits;
}

void mode_s(Scene& sc, double t, const std::vector<int>& bits, double amp) {
    for (double p : {0.0, 1.0, 3.5, 4.5}) sc.pulse(t + p, 0.5, amp);
    for (size_t k = 0; k < bits.size(); k++) sc.pulse(t + 8 + k + (bits[k] ? 0.0 : 0.5), 0.5, amp);
}

sigdet::pulse::Result run(const std::vector<int8_t>& iq) {
    static Analyser a; /* 13 KB: not on the stack */
    a.begin();
    const size_t n = iq.size() / 2;
    for (size_t at = 0; at < n; at += 2048) a.feed(iq.data() + 2 * at, std::min<size_t>(2048, n - at));
    return a.finish();
}

}  // namespace

TEST_CASE("pulse: Mode S parity of a known DF17 frame is 0") {
    /* a published example frame (the standard ADS-B decoding reference) */
    const uint8_t f[14] = {0x8D, 0x48, 0x40, 0xD6, 0x20, 0x2C, 0xC3, 0x71, 0xC3, 0x2C, 0xE0, 0x57, 0x60, 0x98};
    CHECK(sigdet::pulse::modes_parity(f, 88) == 0x576098);
    CHECK(sigdet::pulse::modes_syndrome(f, 112) == 0);
    uint8_t g[14];
    std::copy(f, f + 14, g);
    g[5] ^= 0x10;
    CHECK(sigdet::pulse::modes_syndrome(g, 112) != 0);
}

TEST_CASE("pulse: Mode S replies are counted by their parity, nothing else is named") {
    Rng r{1};
    Scene sc(100000); /* 100 ms */
    int sent17 = 0, sent11 = 0, sentbad = 0, sent4 = 0;
    for (double t = 500; t < 99000; t += 900) {
        const int kind = static_cast<int>(r() % 4);
        if (kind == 0) {
            mode_s(sc, t, frame_bits(17, r, true), 60);
            sent17++;
        } else if (kind == 1) {
            mode_s(sc, t, frame_bits(11, r, true, r() % 16), 50);
            sent11++;
        } else if (kind == 2) {
            mode_s(sc, t, frame_bits(17, r, false), 60);
            sentbad++;
        } else {
            mode_s(sc, t, frame_bits(4, r, true, r() & 0xFFFFFF), 60);
            sent4++;
        }
    }
    const auto res = run(sc.render(r, 4));
    MESSAGE("sent 17/11/bad/4 " << sent17 << "/" << sent11 << "/" << sentbad << "/" << sent4 << " got pre " << res.pre << " es " << res.es_ok << " acq " << res.acq_ok
                                << " bad " << res.ms_bad << " unchk " << res.unchk << " full " << res.pend_full);
    CHECK(res.es_ok >= static_cast<uint32_t>(sent17 * 95 / 100));
    CHECK(res.es_ok <= static_cast<uint32_t>(sent17));
    CHECK(res.acq_ok >= static_cast<uint32_t>(sent11 * 95 / 100));
    CHECK(res.ms_bad >= static_cast<uint32_t>(sentbad * 95 / 100));
    CHECK(res.dme_x + res.dme_y == 0);
    CHECK(res.ssr_s == 0);
}

TEST_CASE("pulse: SSR mode A / C interrogations with P2, Mode S P6; DME X and Y pairs") {
    Rng r{2};
    Scene sc(60000);
    int a = 0, c = 0, s6 = 0;
    for (double t = 300; t < 20000; t += 400) {
        const bool modec = (r() & 1) != 0;
        sc.pulse(t, 0.8, 50);
        sc.pulse(t + 2.0, 0.8, 30); /* P2 (SLS), weaker (still over the 12 dB threshold) */
        sc.pulse(t + (modec ? 21.0 : 8.0), 0.8, 50);
        (modec ? c : a)++;
    }
    for (double t = 20300; t < 30000; t += 400) {
        sc.pulse(t, 0.8, 50);
        sc.pulse(t + 2.0, 0.8, 50);
        sc.pulse(t + 3.5, (r() & 1) ? 16.25 : 30.25, 50);
        s6++;
    }
    int x = 0, y = 0;
    for (double t = 30300; t < 59000; t += 300) {
        const bool ymode = (r() & 1) != 0;
        sc.gauss(t, 3.5, 60);
        sc.gauss(t + (ymode ? 30.0 : 12.0), 3.5, 60);
        (ymode ? y : x)++;
    }
    const auto res = run(sc.render(r, 4));
    MESSAGE("A " << a << "/" << res.ssr_a << " C " << c << "/" << res.ssr_c << " P2 " << res.ssr_p2 << " S " << s6 << "/" << res.ssr_s << " X " << x << "/"
                 << res.dme_x << " Y " << y << "/" << res.dme_y << " es " << res.es_ok << " acq " << res.acq_ok);
    CHECK(res.ssr_a >= static_cast<uint32_t>(a * 9 / 10));
    CHECK(res.ssr_c >= static_cast<uint32_t>(c * 9 / 10));
    CHECK(res.ssr_p2 >= static_cast<uint32_t>((a + c) * 8 / 10));
    CHECK(res.ssr_s >= static_cast<uint32_t>(s6 * 9 / 10));
    CHECK(res.dme_x >= static_cast<uint32_t>(x * 9 / 10));
    CHECK(res.dme_y >= static_cast<uint32_t>(y * 9 / 10));
    CHECK(res.es_ok + res.acq_ok == 0);
}

TEST_CASE("pulse: a radar train gives its PRI and width; noise, a gated carrier and CW count nothing") {
    Rng r{3};
    {
        Scene sc(200000);
        for (double t = 100; t < 199000; t += 1000.0) sc.pulse(t, 1.0, 40); /* 1 ms PRI, 1 us pulses */
        const auto res = run(sc.render(r, 4));
        CHECK(res.pri_us[0] >= 999);
        CHECK(res.pri_us[0] <= 1001);
        CHECK(res.pri_n[0] >= 150);
        uint32_t best = 0;
        for (size_t i = 1; i < sigdet::pulse::kWidthBins; i++)
            if (res.width[i] > res.width[best]) best = static_cast<uint32_t>(i);
        CHECK(best >= 3);
        CHECK(best <= 5);
        CHECK(res.ssr_a + res.ssr_c + res.dme_x + res.dme_y + res.es_ok + res.acq_ok == 0);
    }
    {
        Scene sc(200000); /* noise only */
        const auto res = run(sc.render(r, 6));
        CHECK(res.ssr_a + res.ssr_c + res.ssr_s + res.dme_x + res.dme_y + res.es_ok + res.acq_ok == 0);
    }
    {
        Scene sc(200000); /* a carrier gated in 37 us bursts every 200 us (the local lines of phase 2) */
        for (double t = 50; t < 199000; t += 200) sc.pulse(t, 37, 50);
        const auto res = run(sc.render(r, 4));
        CHECK(res.ssr_a + res.ssr_c + res.ssr_s + res.dme_x + res.dme_y + res.es_ok + res.acq_ok == 0);
        CHECK(res.width[sigdet::pulse::kWidthBins - 1] > 900);
    }
    {
        Scene sc(100000); /* CW well over the noise, pulses on top of it */
        for (double t = 300; t < 99000; t += 300) {
            sc.gauss(t, 3.5, 90);
            sc.gauss(t + 12, 3.5, 90);
        }
        const auto res = run(sc.render(r, 4, 20));
        CHECK(res.es_ok + res.acq_ok + res.ssr_a + res.ssr_c == 0);
        MESSAGE("DME on CW: X " << res.dme_x << " of 330");
    }
}

TEST_CASE("pulse: noise-like bursts (OFDM) never give a PRI longer than the park or of 0 us") {
    /* Bursts whose envelope fluctuates (an OFDM frame, ~400 us, Rayleigh
     * amplitude): a fragment's half-amplitude leading edge can lie before the
     * previous fragment's, and that interval must not wrap to ~2^30 us. */
    Rng r{11};
    Scene sc(200000);
    for (double t0 = 1000; t0 < 199000; t0 += 5000.0) {
        for (double t = t0; t < t0 + 400; t += 0.05) {
            const double amp = 14.0 * std::abs(cplx{r.normal(1.0), r.normal(1.0)});
            sc.pulse(t, 0.05, amp);
        }
    }
    const auto res = run(sc.render(r, 4));
    MESSAGE("OFDM-like bursts: pulses " << res.pulses << " kept " << res.kept << " pri " << res.pri_us[0] << "x" << res.pri_n[0] << " / "
                                        << res.pri_us[1] << "x" << res.pri_n[1] << " / " << res.pri_us[2] << "x" << res.pri_n[2]);
    CHECK(res.pulses > 40);
    for (int k = 0; k < 3; k++) {
        CHECK(res.pri_us[k] <= 200000);
        if (res.pri_n[k]) CHECK(res.pri_us[k] >= 40);
    }
}
