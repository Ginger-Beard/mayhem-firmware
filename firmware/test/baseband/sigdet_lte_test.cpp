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

/* Host tests of the Signature Detect LTE park (baseband/sigdet_lte.hpp, the
 * keys in common/sigdet_lte_park.hpp) and its candidate centres
 * (application/external/signature_detect/sigdet_lte_cand.hpp). Signals are
 * synthetic, to the standards (sigdet_ofdm_synth.hpp), at 30.72 Msps through
 * the gateware's half-band chain to 1.92 Msps and int8, then the firmware's
 * own analyser on them. LTE must be named (root and raster right) at an
 * in-band SNR of 3 dB and up, through multipath, at any load (an idle cell
 * included), FDD and TDD, 1.4..20 MHz, the centre +-300 kHz off with a
 * +-6 kHz frequency error; nothing else may be named: noise, CW, gated
 * carriers, pulse trains (bursts a little longer than 66.7 us among them),
 * NR at 15 / 30 / 60 kHz (an SS block at the centre every 5 ms included),
 * LTE without its sync signals (the uplink's CP), 802.11a/g OFDM, DECT and
 * BLE GFSK. SIGDET_LTE_LONG=1 runs ten times the trials. */

#include "sigdet_lte.hpp"
#include "sigdet_ofdm_synth.hpp"
#include "../../application/external/signature_detect/sigdet_lte_cand.hpp"
#include "doctest.h"

#include <cstdlib>
#include <memory>
#include <vector>

namespace {

using namespace synth;
using sigdet::lte::Analyser;
using sigdet::lte::Result;

constexpr uint32_t kParkSamples = 96000; /* 50 ms */
constexpr double kGenMs = 58.0;

int trials(int n) {
    const char* e = std::getenv("SIGDET_LTE_LONG");
    return (e && *e == '1') ? 10 * n : n;
}

Analyser& analyser() {
    static std::unique_ptr<Analyser> a{new Analyser()};
    return *a;
}

Result run(const std::vector<int8_t>& iq, size_t start) {
    Analyser& a = analyser();
    a.begin(kParkSamples);
    size_t pos = 2 * start;
    while (!a.feed(iq.data() + pos, 2048)) pos += 2 * 2048;
    int steps = 0;
    while (!a.step()) steps++;
    CHECK(steps < 400);
    return a.result();
}

/* 30.72 Msps -> offset, noise for an in-band SNR (dB, over the 1.92 MHz slice), gateware chain, int8 */
std::vector<int8_t> front(std::vector<cd> x, double f_off, double snr_db, double rms, Rng& rng) {
    shift(x, f_off, kFsGen, rng.uniform() * 6.28);
    const double ps = mean_power(fpga_to_192(x));
    add_noise(x, ps / std::pow(10, snr_db / 10) * 16.0, rng);
    return to_int8(fpga_to_192(x), rms, rng);
}

}  // namespace

TEST_CASE("lte: the PSS templates and the raster bins") {
    /* 100 kHz steps on the 7.5 kHz grid: 13 1/3 bins, the rest in 2.5 kHz */
    Rng rng(1);
    LteParams p;
    p.ms = kGenMs;
    p.nid2 = 1;
    p.nrb = 25;
    const auto iq = front(lte(p, rng), 0, 20, 25, rng);
    const Result r = run(iq, 1234);
    CHECK(r.key_a == 1);
    CHECK(r.key_b == 1);
    CHECK(r.root == 1);
    CHECK(r.raster == 0);
    CHECK(sigdet::lte::is_lte(r));
    Result d = r;
    d.drops = 1;
    CHECK_FALSE(sigdet::lte::is_lte(d)); /* a lost DMA buffer: no verdict */
}

TEST_CASE("lte: named across bandwidth, duplex, load, root, raster, frequency error and multipath") {
    static const int nrbs[6] = {6, 15, 25, 50, 75, 100};
    int named = 0, n = 0;
    for (int s = 0; s < trials(18); s++) {
        Rng rng(100 + s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = s % 3;
        p.nrb = nrbs[s % 6];
        p.tdd = (s % 4) == 3;
        p.load = (s % 5) * 0.25;
        const int ras = (s % 7) - 3;
        const double cfo = (rng.uniform() * 2 - 1) * 6000;
        auto x = lte(p, rng);
        if (s & 1) x = multipath(x, 4.0, rng);
        const double snr = 3 + 17 * rng.uniform();
        const auto iq = front(x, ras * 100e3 + cfo, snr, 12 + 30 * rng.uniform(), rng);
        const Result r = run(iq, rng() % 8000);
        n++;
        if (sigdet::lte::is_lte(r)) {
            named++;
            CHECK(r.root == p.nid2);
            if (r.raster != ras) MESSAGE("seed " << s << " raster " << int(r.raster) << " want " << ras << " cfo " << r.cfo_10hz * 10 << " want " << cfo << " nrb " << p.nrb << " mp " << (s & 1) << " snr " << snr);
            CHECK(r.raster == ras);
        } else {
            MESSAGE("missed: seed " << s << " a=" << int(r.key_a) << " b=" << int(r.key_b) << " pss " << r.pss1_milli << "/" << r.pss2_milli << " snr " << snr);
        }
    }
    CHECK(named >= n - n / 10); /* >= 90 % at 3..20 dB (the long run measures the rest) */
}

TEST_CASE("lte: a mirrored spectrum shows root 25 as the diagnostic root 38, not named") {
    Rng rng(4242);
    LteParams p;
    p.ms = kGenMs;
    p.nid2 = 0;
    p.nrb = 50;
    auto x = lte(p, rng);
    for (auto& v : x) v = std::conj(v);
    const Result r = run(front(x, 0, 15, 25, rng), 3000);
    CHECK(r.key_a == 1);
    CHECK(r.root == 3);
    CHECK_FALSE(sigdet::lte::is_lte(r));
}

TEST_CASE("lte: an idle cell (reference symbols, PSS / SSS only)") {
    int named = 0;
    for (int s = 0; s < trials(4); s++) {
        Rng rng(300 + s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = s % 3;
        p.nrb = 50;
        p.load = 0.0;
        const auto iq = front(lte(p, rng), 0, 10, 25, rng);
        const Result r = run(iq, rng() % 8000);
        named += sigdet::lte::is_lte(r) ? 1 : 0;
    }
    CHECK(named == trials(4));
}

TEST_CASE("lte: nothing else is named") {
    int names = 0, total = 0;
    auto check = [&](const char* what, const std::vector<int8_t>& iq, Rng& rng) {
        const Result r = run(iq, rng() % 8000);
        total++;
        if (sigdet::lte::is_lte(r)) {
            names++;
            MESSAGE("wrong name: " << what);
        }
    };
    const int t = trials(3);
    for (int s = 0; s < t; s++) {
        Rng rng(500 + s);
        {
            std::vector<cd> x(static_cast<size_t>(kGenMs * 30720), cd{0, 0});
            add_noise(x, 1, rng);
            check("noise", to_int8(fpga_to_192(x), 4 + 25 * rng.uniform(), rng), rng);
        }
        check("cw", front(gated(kGenMs, 1, 1, (rng.uniform() * 2 - 1) * 600e3, rng), 0, 40, 25, rng), rng);
        check("gated 40 us / 1 ms", front(gated(kGenMs, 40e-6, 1e-3, 1e3, rng), 0, 30, 25, rng), rng);
        check("pulses 5 us / 66.7 us", front(gated(kGenMs, 5e-6, 66.6667e-6, 0, rng), 0, 30, 25, rng), rng);
        check("bursts 70 us / 5 ms", front(gated(kGenMs, (67 + 12 * rng.uniform()) * 1e-6, 5e-3, 2e3, rng), 0, 30, 25, rng), rng);
        check("pulses 1 us / 5 ms", front(gated(kGenMs, 1e-6, 5e-3, 0, rng), 0, 30, 25, rng), rng);
        for (int mu = 0; mu < 3; mu++) {
            NrParams p;
            p.ms = kGenMs;
            p.mu = mu;
            p.nrb = mu == 0 ? 52 : (mu == 1 ? 51 : 24);
            p.load = rng.uniform();
            check("NR", front(nr(p, rng), 0, 20, 25, rng), rng);
        }
        {
            NrParams p; /* the hard one: NR 15 kHz (key A's numerology) with its SS block at the centre every 5 ms, little load */
            p.ms = kGenMs;
            p.mu = 0;
            p.nrb = 52;
            p.load = 0.1;
            p.ssb_ms = 5;
            p.nid2 = s % 3;
            check("NR15 SSB at the centre", front(nr(p, rng), ((s % 7) - 3) * 100e3, 25, 25, rng), rng);
        }
        {
            LteParams p;
            p.ms = kGenMs;
            p.sync = false;
            check("LTE without PSS/SSS", front(lte(p, rng), 0, 20, 25, rng), rng);
        }
        check("Wi-Fi OFDM", front(wifi_ofdm(kGenMs, 0.5, rng), (rng.uniform() * 2 - 1) * 8e6, 20, 25, rng), rng);
        check("DECT GFSK", front(gfsk_bursts(kGenMs, 1.152e6, 0.5, 424, 10e-3 / 12, rng), 0, 20, 25, rng), rng);
        check("BLE GFSK", front(gfsk_bursts(kGenMs, 1e6, 0.5, 300, 0.6e-3, rng), 0, 20, 25, rng), rng);
    }
    CHECK(total == t * 14);
    CHECK(names == 0);
}

TEST_CASE("lte: candidate centres from a sweep") {
    using namespace sigdet::ltecand;
    /* a 100 MHz band of 320 points (312.5 kHz): floor -900 cdB, carriers 25 dB up */
    const uint32_t lo = 1900000;
    const double step = 100000.0 / 320;
    auto band = [&](std::vector<int16_t>& lv, double a, double b) {
        for (size_t x = 0; x < lv.size(); x++) {
            const double f = lo + x * step + step / 2;
            if (f >= a && f <= b) lv[x] = 1600;
        }
    };
    auto freq = [&](size_t x) { return static_cast<uint32_t>(lo + x * step + step / 2); };
    {
        std::vector<int16_t> lv(320, -900);
        band(lv, 1932500 - 4500, 1932500 + 4500); /* a 10 MHz carrier */
        band(lv, 1952500 - 2250, 1952500 + 2250); /* a 5 MHz carrier */
        uint32_t c[18];
        const size_t n = centres([&](size_t x) { return int32_t(lv[x]); }, freq, lv.size(), 312, 1930000, 1995000, c, 18);
        REQUIRE(n == 2);
        CHECK(dist(c[0], 1932500) <= 200);
        CHECK(dist(c[1], 1952500) <= 200);
    }
    {
        /* two 10 MHz carriers side by side with no dip the sweep resolves: edge candidates */
        std::vector<int16_t> lv(320, -900);
        band(lv, 1965000 - 4500, 1975000 + 4500);
        uint32_t c[18];
        const size_t n = centres([&](size_t x) { return int32_t(lv[x]); }, freq, lv.size(), 312, 1930000, 1995000, c, 18);
        bool a = false, b = false;
        for (size_t i = 0; i < n; i++) {
            a = a || dist(c[i], 1965000) <= 300;
            b = b || dist(c[i], 1975000) <= 300;
        }
        CHECK(a);
        CHECK(b);
        CHECK(n <= kMaxPer);
    }
    {
        /* the table: merge, pick, the two-park name, the drop */
        Table t{};
        const uint32_t f1[2] = {1932500, 1952500};
        merge(t, 0, f1, 2);
        REQUIRE(t.n == 2);
        bool nn = false;
        verdict(t.c[0], true, 2, 1932600, 10, nn);
        CHECK(t.c[0].state == PENDING);
        CHECK_FALSE(nn);
        CHECK(pick(t, 11) == 0); /* the pending one again */
        verdict(t.c[0], true, 2, 1932600, 20, nn);
        CHECK(t.c[0].state == NAMED);
        CHECK(nn);
        verdict(t.c[0], false, 0, 0, 30, nn);
        verdict(t.c[0], false, 0, 0, 40, nn);
        CHECK(t.c[0].state == NAMED);
        verdict(t.c[0], false, 0, 0, 50, nn);
        CHECK(t.c[0].state == IDLE);
        /* a different root on the second park: not named, pending once more there; a third that disagrees
         * again: back in turn (idle) */
        verdict(t.c[1], true, 0, 1952500, 10, nn);
        verdict(t.c[1], true, 1, 1952500, 20, nn);
        CHECK(t.c[1].state == PENDING);
        CHECK(t.c[1].root == 1);
        CHECK_FALSE(nn);
        verdict(t.c[1], true, 2, 1952500, 30, nn);
        CHECK(t.c[1].state == IDLE);
        CHECK_FALSE(nn);
        CHECK(t.c[0].slot != t.c[1].slot);
        /* unseen, unnamed: gone after kUnseenDrop dwells */
        for (int i = 0; i < kUnseenDrop; i++) merge(t, 0, f1, 1);
        CHECK(t.n == 1);
    }
}

/* On the air (2026-12-16) the PCS and AWS downlinks filled their bands edge to edge: the sweep's runs gave
 * centres from the run's edges only, none within the park's +-300 kHz of the LTE carriers found later by a
 * raster scan (one AWS-1 and one AWS-3 carrier). This is that case, and the scan that reaches them. */
TEST_CASE("lte: carriers edge to edge: the sweep's centres miss them, the line's scan reaches every centre") {
    using namespace sigdet::ltecand;
    const uint32_t lo = 2100000;
    const double step = 100000.0 / 320;
    auto freq = [&](size_t x) { return static_cast<uint32_t>(lo + x * step + step / 2); };
    std::vector<int16_t> lv(320, -900);
    for (size_t x = 0; x < lv.size(); x++) {
        const double f = lo + x * step + step / 2;
        if (f >= 2110000 && f <= 2180000) lv[x] = 1300 + static_cast<int16_t>((x * 37) % 200); /* a 70 MHz run, ragged */
    }
    uint32_t c[18];
    const size_t n = centres([&](size_t x) { return int32_t(lv[x]); }, freq, lv.size(), 312, 2110000, 2199000, c, 18);
    const uint32_t carriers[2] = {2132500, 2162500}; /* 10 MHz carriers inside the run, not at its edges */
    for (uint32_t cf : carriers) {
        bool near = false;
        for (size_t i = 0; i < n; i++) near = near || dist(c[i], cf) <= 300;
        CHECK_FALSE(near); /* the failure seen on the air: no park would search there */
    }
    /* the scan: every 100 kHz raster centre in lo..hi within 300 kHz of a point, one pass of the points */
    uint32_t next = 0;
    std::vector<uint32_t> pts;
    for (int k = 0; k < 400; k++) {
        const uint32_t f = scan_next(next, 2110000, 2199000, 600);
        if (!pts.empty() && f == pts.front()) break;
        pts.push_back(f);
    }
    CHECK(pts.size() == 149);
    for (uint32_t r = 2110000; r <= 2199000; r += 100) {
        uint32_t best = 0xFFFFFFFFu;
        for (uint32_t p : pts) best = dist(p, r) < best ? dist(p, r) : best;
        if (best > 300) FAIL_CHECK("raster centre " << r << " not covered");
    }
    /* a scan point with both keys at the carrier: a new candidate, pending; the next park there names it */
    Table t{};
    const uint32_t f1[1] = {2112500};
    merge(t, 0, f1, 1);
    int i = adopt(t, 0, 2162500);
    REQUIRE(i == 1);
    bool nn = false;
    verdict(t.c[i], true, 1, 2162500, 100, nn);
    CHECK(t.c[i].state == PENDING);
    CHECK(pick_due(t, 101) == i);
    verdict(t.c[i], true, 1, 2162500, 104, nn);
    CHECK(t.c[i].state == NAMED);
    CHECK(nn);
    CHECK(t.c[0].slot != t.c[1].slot);
    /* the same carrier from another scan point: the same candidate */
    CHECK(adopt(t, 0, 2162700) == i);
    /* a scan point on a Zadoff-Chu alias 13 subcarriers off: pending there, the park there finds the true
     * centre (disagrees), pending at the true centre, then named */
    i = adopt(t, 0, 2132305);
    REQUIRE(i == 2);
    verdict(t.c[i], true, 2, 2132305, 200, nn);
    verdict(t.c[i], true, 2, 2132500, 204, nn);
    CHECK(t.c[i].state == PENDING);
    CHECK_FALSE(nn);
    verdict(t.c[i], true, 2, 2132500, 208, nn);
    CHECK(t.c[i].state == NAMED);
    CHECK(nn);
    /* a full table: a new place replaces the idle one parked longest ago, never a named or pending one */
    Table u{};
    for (uint32_t k = 0; k < kMaxCand; k++) {
        const int j = adopt(u, 0, 2110000 + 1000 * k);
        REQUIRE(j == static_cast<int>(k));
        u.c[j].last_s = 10 + k;
    }
    u.c[0].state = NAMED;
    u.c[1].state = PENDING;
    const int j = adopt(u, 0, 2190000);
    CHECK(j == 2);
    for (uint32_t k = 0; k < kMaxCand; k++) u.c[k].state = NAMED;
    CHECK(adopt(u, 0, 2195000) == -1);
}
