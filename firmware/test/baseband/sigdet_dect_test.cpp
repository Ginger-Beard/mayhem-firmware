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

/* Host tests of the DECT path of Signature Detect: the R-CRC and slot test
 * (sigdet_dect.hpp) and the pattern receiver (sigdet::PatternDemod) at
 * 1.152 Mb/s, 4 samples a bit (4.608 Msps), synthetic and, when given, on a
 * real recording:
 *   SIGDET_DECT_IQ  int8 I/Q at 4.608 Msps with one DECT carrier at +fs/4
 *                   (made from a recording outside the repository)
 * Synthetic signals: GFSK BT 0.5, h 0.5 (288 kHz deviation), built in samples:
 * 4 samples a bit and fs/16 deviation are the same waveform at 4.608 Msps as
 * BLE's at 4 Msps. */

#include "sigdet_dsp.hpp"
#include "sigdet_dect.hpp"
#include "doctest.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.141592653589793238463;
constexpr size_t kSps = 4;
constexpr double kFs = sigdet::dect::kSampleRate;
using cplx = std::complex<double>;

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

double gauss_pulse(double t) {
    const double c = kPi * 0.5 * std::sqrt(2.0 / std::log(2.0));
    return 0.5 * (std::erf(c * (t + 0.5)) - std::erf(c * (t - 0.5)));
}

/* Adds GFSK of bits (BT 0.5, deviation dev_hz, at f_hz) to x from sample at. */
void add_gfsk(std::vector<cplx>& x, size_t at, const std::vector<int>& bits, double f_hz, double amp, double dev_hz = 288000, double phase0 = 0.7) {
    constexpr size_t kFine = 8;
    const size_t per = kSps * kFine;
    std::vector<double> freq((bits.size() + 8) * per, 0.0);
    for (size_t k = 0; k < bits.size(); k++) {
        const double a = bits[k] ? 1.0 : -1.0;
        const long start = static_cast<long>((k + 4) * per) + static_cast<long>(per / 2) - static_cast<long>(3 * per);
        for (size_t i = 0; i < 6 * per; i++) {
            const long t = start + static_cast<long>(i);
            if (t >= 0 && t < static_cast<long>(freq.size())) freq[t] += a * gauss_pulse((i + 0.5) / per - 3.0);
        }
    }
    double phase = phase0;
    for (size_t f = 0; f < freq.size(); f++) {
        phase += 2 * kPi * (dev_hz * freq[f] + f_hz) / (kFs * kFine);
        if (f % kFine == 0 && at + f / kFine < x.size()) x[at + f / kFine] += amp * std::polar(1.0, phase);
    }
}

std::vector<int8_t> quantise(const std::vector<cplx>& x) {
    std::vector<int8_t> iq(2 * x.size());
    for (size_t i = 0; i < x.size(); i++) {
        iq[2 * i] = static_cast<int8_t>(std::max(-128.0, std::min(127.0, std::round(x[i].real()))));
        iq[2 * i + 1] = static_cast<int8_t>(std::max(-128.0, std::min(127.0, std::round(x[i].imag()))));
    }
    return iq;
}

void collect(void* ctx, const sigdet::PatternHit& h) {
    static_cast<std::vector<sigdet::PatternHit>*>(ctx)->push_back(h);
}

std::vector<sigdet::PatternHit> run(sigdet::PatternDemod& d, const std::vector<int8_t>& iq) {
    std::vector<sigdet::PatternHit> out;
    const size_t n = iq.size() / 2;
    for (size_t at = 0; at < n; at += 2048) d.execute(iq.data() + 2 * at, std::min<size_t>(2048, n - at), collect, &out);
    std::vector<int8_t> tail(2 * 1024, 0);
    d.execute(tail.data(), 1024, collect, &out);
    return out;
}

sigdet::PatternConfig dect_config(bool handset) {
    sigdet::PatternConfig c;
    c.sync = handset ? sigdet::dect::kSfieldPp : sigdet::dect::kSfieldRfp;
    c.sync_bits = sigdet::dect::kSfieldBits;
    c.max_errors = sigdet::dect::kSfieldErrors;
    c.payload_bits = sigdet::dect::kAfieldBits;
    c.rate = sigdet::PatternRate::R1152K;
    return c;
}

/* An A-field with a good R-CRC from 48 random bits. */
uint64_t afield(Rng& r) {
    const uint64_t body = ((static_cast<uint64_t>(r()) << 32) | r()) & 0xFFFFFFFFFFFF0000ull;
    return body | sigdet::dect::rcrc(body);
}

/* A P32 burst: S-field, A-field, 320 B-field bits, 4 X-CRC bits. */
std::vector<int> burst_bits(uint32_t sfield, uint64_t a, Rng& r) {
    std::vector<int> b;
    for (int i = 31; i >= 0; i--) b.push_back((sfield >> i) & 1);
    for (int i = 63; i >= 0; i--) b.push_back(static_cast<int>((a >> i) & 1));
    for (int i = 0; i < 324; i++) b.push_back(r() & 1);
    return b;
}

/* Last S-field bit's sample for a burst added at `at` (4 lead bits). */
uint32_t sfield_end(size_t at) {
    return static_cast<uint32_t>(at + (4 + 31) * kSps);
}

}  // namespace

TEST_CASE("dect: R-CRC good, a bit flipped bad, inverted counted apart") {
    Rng r{11};
    for (int i = 0; i < 2000; i++) {
        const uint64_t a = afield(r);
        CHECK(sigdet::dect::check_afield(a) == sigdet::dect::CHECK_OK);
        CHECK(sigdet::dect::check_afield(~a) == sigdet::dect::CHECK_INV);
        const uint64_t flip = a ^ (1ull << (r() % 64));
        CHECK(sigdet::dect::check_afield(flip) == sigdet::dect::CHECK_BAD);
    }
    /* the generator and the inverted last bit: an all-zero A-field does not check */
    CHECK(sigdet::dect::rcrc(0) == 1);
    CHECK(sigdet::dect::check_afield(0) == sigdet::dect::CHECK_BAD);
}

TEST_CASE("dect: random 64 bit words pass the R-CRC about 1 in 65536") {
    Rng r{12};
    int ok = 0;
    const int n = 2000000;
    for (int i = 0; i < n; i++) {
        const uint64_t w = (static_cast<uint64_t>(r()) << 32) | r();
        ok += sigdet::dect::check_afield(w) == sigdet::dect::CHECK_OK;
    }
    CHECK(ok < 3 * n / 65536 + 10);
}

TEST_CASE("dect: slot pairs") {
    using sigdet::dect::SlotPairs;
    SlotPairs s;
    CHECK(s.add(1000) == 0);
    CHECK(s.add(1000 + sigdet::dect::kFrameSamples) == 1);
    CHECK(s.add(1000 + 2 * sigdet::dect::kFrameSamples + 3) == 2); /* whole slots from both */
    CHECK(s.pairs() == 3);
    s.reset();
    CHECK(s.add(5000) == 0);
    CHECK(s.add(5000 + sigdet::dect::kSlotSamples + 4) == 0); /* 1 bit off: no */
    CHECK(s.add(5000 + 18588) == 0);                          /* another base, unsynchronised */
    CHECK(s.add(5000 + 100) == 0);
    CHECK(s.pairs() == 0);
    s.reset();
    /* the sample count wraps */
    CHECK(s.add(0xFFFFFF00u) == 0);
    CHECK(s.add(0xFFFFFF00u + 2 * sigdet::dect::kFrameSamples) == 1);
    /* more than kKeep bursts: still bounded, still pairs */
    s.reset();
    for (uint32_t k = 0; k < 20; k++) s.add(77 + k * sigdet::dect::kFrameSamples);
    CHECK(s.bursts() == SlotPairs::kKeep);
    CHECK(s.pairs() > 20);
}

TEST_CASE("dect: base bursts a frame apart, found with their A-fields and timing; the handset config ignores them") {
    Rng r{3};
    const size_t len = 3 * sigdet::dect::kFrameSamples + 4000;
    for (double cfo : {0.0, -40000.0, 50000.0}) {
        std::vector<cplx> x(len);
        for (auto& v : x) v = cplx{r.normal(3), r.normal(3)};
        std::vector<uint64_t> sent;
        std::vector<uint32_t> ends;
        for (int k = 0; k < 3; k++) {
            const size_t at = 500 + k * sigdet::dect::kFrameSamples;
            sent.push_back(afield(r));
            add_gfsk(x, at, burst_bits(sigdet::dect::kSfieldRfp, sent.back(), r), kFs / 4 + cfo, 40);
            ends.push_back(sfield_end(at));
        }
        const auto iq = quantise(x);
        sigdet::PatternDemod d;
        REQUIRE(d.configure(dect_config(false)));
        const auto hits = run(d, iq);
        REQUIRE(hits.size() == 3);
        sigdet::dect::SlotPairs s;
        for (size_t i = 0; i < 3; i++) {
            CHECK(hits[i].payload == sent[i]);
            CHECK(sigdet::dect::check_afield(hits[i].payload) == sigdet::dect::CHECK_OK);
            /* the front end's delay is a few samples; the spacing is exact */
            CHECK(std::abs(static_cast<int32_t>(hits[i].end_sample - ends[i])) <= 8);
            CHECK(std::abs(static_cast<int32_t>((hits[i].end_sample - hits[0].end_sample) - (ends[i] - ends[0]))) <= 1);
            s.add(hits[i].end_sample);
        }
        CHECK(s.pairs() == 3);
        sigdet::PatternDemod pp;
        REQUIRE(pp.configure(dect_config(true)));
        CHECK(run(pp, iq).empty());
    }
}

TEST_CASE("dect: handset bursts with the handset config") {
    Rng r{4};
    std::vector<cplx> x(sigdet::dect::kFrameSamples + 6000);
    for (auto& v : x) v = cplx{r.normal(3), r.normal(3)};
    const uint64_t a = afield(r);
    add_gfsk(x, 1000, burst_bits(sigdet::dect::kSfieldPp, a, r), kFs / 4, 30);
    add_gfsk(x, 1000 + 12 * sigdet::dect::kSlotSamples, burst_bits(sigdet::dect::kSfieldPp, a, r), kFs / 4, 30);
    const auto iq = quantise(x);
    sigdet::PatternDemod d;
    REQUIRE(d.configure(dect_config(true)));
    const auto hits = run(d, iq);
    REQUIRE(hits.size() == 2);
    CHECK(sigdet::dect::check_afield(hits[0].payload) == sigdet::dect::CHECK_OK);
    sigdet::dect::SlotPairs s;
    s.add(hits[0].end_sample);
    CHECK(s.add(hits[1].end_sample) == 1);
    sigdet::PatternDemod b;
    REQUIRE(b.configure(dect_config(false)));
    CHECK(run(b, iq).empty());
}

TEST_CASE("dect: mirrored spectrum reads as the other S-field with an inverted A-field (never named)") {
    Rng r{5};
    std::vector<cplx> x(20000);
    for (auto& v : x) v = cplx{r.normal(3), r.normal(3)};
    add_gfsk(x, 1000, burst_bits(sigdet::dect::kSfieldRfp, afield(r), r), kFs / 4, 40, -288000);
    const auto iq = quantise(x);
    sigdet::PatternDemod d;
    REQUIRE(d.configure(dect_config(true)));
    const auto hits = run(d, iq);
    REQUIRE(hits.size() == 1);
    CHECK(sigdet::dect::check_afield(hits[0].payload) == sigdet::dect::CHECK_INV);
}

TEST_CASE("dect: noise and random 1.152 Mb/s GFSK give no R-CRC-valid hit") {
    Rng r{6};
    const size_t len = 2 * 4608000; /* 2 s */
    std::vector<cplx> x(len);
    for (auto& v : x) v = cplx{r.normal(20), r.normal(20)};
    /* random GFSK in a quarter of it (no S-field on purpose: chance syncs only) */
    std::vector<int> bits(len / 4 / kSps);
    for (auto& b : bits) b = r() & 1;
    add_gfsk(x, len / 2, bits, kFs / 4, 40);
    const auto iq = quantise(x);
    for (bool handset : {false, true}) {
        sigdet::PatternDemod d;
        REQUIRE(d.configure(dect_config(handset)));
        const auto hits = run(d, iq);
        int good = 0;
        for (const auto& h : hits) good += sigdet::dect::check_afield(h.payload) == sigdet::dect::CHECK_OK;
        CHECK(good == 0);
        MESSAGE("chance S-field syncs in 2 s: " << hits.size());
    }
}

TEST_CASE("recording: DECT base on one carrier (SIGDET_DECT_IQ)") {
    const char* path = std::getenv("SIGDET_DECT_IQ");
    if (!path) {
        MESSAGE("skipped: SIGDET_DECT_IQ not set");
        return;
    }
    std::ifstream f(path, std::ios::binary);
    REQUIRE(f.good());
    std::vector<int8_t> iq((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    for (bool handset : {false, true}) {
        sigdet::PatternDemod d;
        REQUIRE(d.configure(dect_config(handset)));
        const auto hits = run(d, iq);
        int ok = 0, inv = 0, bad = 0;
        sigdet::dect::SlotPairs s;
        uint32_t pairs = 0;
        for (const auto& h : hits) {
            const auto c = sigdet::dect::check_afield(h.payload);
            ok += c == sigdet::dect::CHECK_OK;
            inv += c == sigdet::dect::CHECK_INV;
            bad += c == sigdet::dect::CHECK_BAD;
            if (c == sigdet::dect::CHECK_OK) pairs += s.add(h.end_sample);
        }
        MESSAGE(std::string(handset ? "PP" : "RFP") << " hits " << hits.size() << " crc ok " << ok << " inv " << inv << " bad " << bad << " pairs " << pairs);
        if (!handset) {
            CHECK(ok > 100);
            CHECK(pairs > 0);
        } else {
            CHECK(ok == 0);
        }
    }
}
