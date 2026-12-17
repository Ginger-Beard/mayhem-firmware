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
 * BLE GFSK. SIGDET_LTE_LONG=1 runs ten times the trials.
 *
 * NR at 15 kHz SCS (the same park with the NR search asked for): SS bursts to
 * 38.211 / 38.213 (case A, PSS / PBCH / SSS / PBCH, 1..4 blocks every 20 ms)
 * on carriers of 5..40 MHz, the SS block at raster points -250..+250 kHz from
 * the park's centre, idle to fully loaded, multipath, +-2 kHz of receiver error:
 * named with the right PSS index and raster point from 0 dB in-band SNR up;
 * never named: a capture between SS bursts, LTE (idle included, with or
 * without its PSS), NR at 30 kHz SCS (cases B and C), an SS block one
 * subcarrier off the raster, Wi-Fi, GFSK, noise, CW, gated carriers; LTE with
 * an NR SS block in the same slice (DSS) stays LTE with an NR note. The NR
 * search leaves every LTE result as it was.
 *
 * NR at 30 kHz SCS (a park centred on a sync raster point): cases B and C,
 * 4 or 8 blocks a burst, idle to fully loaded: named from 3 dB; never named:
 * between bursts, NR15 SS blocks, LTE (idle included), Wi-Fi, GFSK, noise, CW,
 * gated carriers. */

#include "sigdet_lte.hpp"
#include "sigdet_ofdm_synth.hpp"
#include "../../application/external/signature_detect/sigdet_lte_cand.hpp"
#include "doctest.h"

#include <algorithm>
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

Result run(const std::vector<int8_t>& iq, size_t start, uint8_t nr = 0) { /* nr: Analyser::kNr15 / kNr30 */
    Analyser& a = analyser();
    a.begin(kParkSamples, nr);
    REQUIRE(2 * (start + kParkSamples + 2048) <= iq.size());
    size_t pos = 2 * start;
    while (!a.feed(iq.data() + pos, 2048)) pos += 2 * 2048;
    int steps = 0;
    while (!a.step()) steps++;
    CHECK(steps < (nr ? 650 : 400));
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

/* ------------------------------------------------------------------------------------------- NR, 15 kHz SCS */
namespace {

constexpr double kNrGenMs = 85.0; /* a 50 ms park from up to 30 ms in */

/* a capture (10.33 ms from start) that holds the burst at burst_ms + 20 ms */
size_t start_with_burst(double burst_ms, Rng& rng) {
    return static_cast<size_t>((burst_ms + 20.0 - 0.2 - 9.0 * rng.uniform()) * 1920.0);
}

bool same_lte(const Result& a, const Result& b) {
    bool same = a.samples == b.samples && a.drops == b.drops && a.clip == b.clip && a.level_cdb == b.level_cdb;
    for (size_t k = 0; k < sigdet::lte::kNumLags; k++) same = same && a.acf_milli[k] == b.acf_milli[k];
    return same && a.cp_milli == b.cp_milli && a.cp_pk_x10 == b.cp_pk_x10 && a.cp_win == b.cp_win && a.key_a == b.key_a &&
           a.key_b == b.key_b && a.root == b.root && a.raster == b.raster && a.cfo_10hz == b.cfo_10hz && a.pmr1_x10 == b.pmr1_x10 &&
           a.pss1_milli == b.pss1_milli && a.pss2_milli == b.pss2_milli && a.other_milli == b.other_milli &&
           a.coh_milli == b.coh_milli && a.flat_milli == b.flat_milli && a.cands == b.cands && a.cfo_a_hz == b.cfo_a_hz;
}

}  // namespace

TEST_CASE("nr15: the SS block's PSS and SSS to 38.211") {
    /* the m-sequences' first values (x(0..6) given, the recursions), the three PSS 43 apart */
    CHECK(nr_pss(0, 0) == 1);
    CHECK(nr_pss(0, 1) == -1);
    CHECK(nr_pss(1, 0) == nr_pss(0, 43));
    CHECK(nr_pss(2, 0) == nr_pss(0, 86));
    int sum = 0;
    for (int n = 0; n < 127; n++) sum += nr_pss(0, n);
    CHECK(sum == -1); /* an m-sequence: one more -1 than +1 */
    for (int n = 0; n < 127; n++) CHECK((nr_sss(0, 0, n) == 1 || nr_sss(0, 0, n) == -1));
}

TEST_CASE("nr15: named at the sync raster points, any load, PSS index, multipath and receiver error") {
    int named = 0, n = 0;
    for (int s = 0; s < trials(12); s++) {
        Rng rng(7000 + s);
        NrSsbParams p;
        p.ms = kNrGenMs;
        p.mu = 0;
        p.nrb = (s % 3 == 0) ? 25 : (s % 3 == 1 ? 52 : 106);
        p.load = (s % 5) * 0.25;
        p.nid2 = s % 3;
        p.nid1 = (53 * s) % 336;
        p.ss_k = static_cast<int>(rng() % 41) - 20;
        if (p.nrb == 25) p.ss_k = static_cast<int>(rng() % 11) - 5;
        p.period_ms = 20;
        p.t_burst_ms = 1 + (rng() % 8);
        p.nssb = 1 + static_cast<int>(rng() % 4);
        const int j = static_cast<int>(rng() % 6) - 3; /* SS_REF = centre + 100 kHz j + 50 kHz */
        const double cfo = (rng.uniform() * 2 - 1) * 2000;
        auto x = nr_ssb(p, rng);
        if (s & 1) x = multipath(x, 3.0, rng);
        const double snr = 23 * rng.uniform();
        const auto iq = front(x, (100e3 * j + 50e3) - p.ss_k * 15e3 + cfo, snr, 8 + 30 * rng.uniform(), rng);
        const Result r = run(iq, start_with_burst(p.t_burst_ms, rng), true);
        n++;
        CHECK_FALSE(sigdet::lte::is_lte(r));
        if (sigdet::lte::is_nr15(r)) {
            named++;
            CHECK(r.nr_root == p.nid2);
            CHECK(r.nr_raster == j);
            CHECK(r.nr_sc == 0);
        } else {
            MESSAGE("missed: seed " << s << " a=" << int(r.key_a) << " pass=" << int(r.nr_pass) << " key=" << int(r.nr_key) << " pss " << r.nr_pss_milli << " sss " << r.nr_sss_milli << " snr " << snr);
        }
    }
    CHECK(named >= n - n / 10); /* >= 90 % at 0..23 dB */
}

TEST_CASE("nr15: never named without an SS block in the capture, nor on anything else") {
    int names = 0, total = 0;
    auto check = [&](const char* what, const Result& r) {
        total++;
        if (sigdet::lte::is_nr15(r)) {
            names++;
            MESSAGE("wrong NR name: " << what);
        }
    };
    const int t = trials(2);
    for (int s = 0; s < t; s++) {
        Rng rng(8000 + s);
        {   /* the SS bursts every 20 ms, the capture between them */
            NrSsbParams p;
            p.ms = kNrGenMs;
            p.nrb = 52;
            p.load = 0.5;
            p.nid2 = s % 3;
            p.t_burst_ms = 1 + (rng() % 8);
            const auto iq = front(nr_ssb(p, rng), (static_cast<int>(rng() % 6) - 3) * 100e3 + 50e3, 15, 25, rng);
            check("NR15, the capture between bursts", run(iq, static_cast<size_t>((p.t_burst_ms + 21.9) * 1920), true));
        }
        {
            LteParams p;
            p.ms = kGenMs;
            p.nid2 = s % 3;
            p.nrb = 50;
            p.load = 0.5;
            check("LTE", run(front(lte(p, rng), (static_cast<int>(rng() % 7) - 3) * 100e3, 15, 25, rng), rng() % 8000, true));
            p.load = 0;
            check("LTE idle", run(front(lte(p, rng), 0, 10, 25, rng), rng() % 8000, true));
            p.sync = false;
            p.load = 0.5;
            check("LTE without PSS/SSS", run(front(lte(p, rng), 0, 20, 25, rng), rng() % 8000, true));
        }
        for (int cb = 0; cb < 2; cb++) { /* NR at 30 kHz: cases C and B, the SS block every 5 ms */
            NrSsbParams p;
            p.ms = kGenMs;
            p.mu = 1;
            p.nrb = 51;
            p.load = rng.uniform();
            p.nid2 = s % 3;
            p.ss_k = static_cast<int>(rng() % 21) - 10;
            p.period_ms = 5;
            p.case_b = cb != 0;
            check("NR30 SS blocks", run(front(nr_ssb(p, rng), (static_cast<int>(rng() % 6) - 3) * 100e3 + 50e3 - p.ss_k * 30e3, 15, 25, rng), rng() % 8000, true));
        }
        {   /* an SS block whose PSS sits one subcarrier off the raster (the older generator's mapping): found, never on it */
            NrParams p;
            p.ms = kGenMs;
            p.mu = 0;
            p.nrb = 52;
            p.load = 0.1;
            p.ssb_ms = 5;
            p.nid2 = s % 3;
            const Result r = run(front(nr(p, rng), (static_cast<int>(rng() % 6) - 3) * 100e3 + 50e3, 25, 25, rng), rng() % 8000, true);
            CHECK(r.nr_key == 0);
            check("NR15, PSS off the raster", r);
        }
        {
            std::vector<cd> x(static_cast<size_t>(kGenMs * 30720), cd{0, 0});
            add_noise(x, 1, rng);
            check("noise", run(to_int8(fpga_to_192(x), 4 + 25 * rng.uniform(), rng), rng() % 8000, true));
        }
        check("cw", run(front(gated(kGenMs, 1, 1, (rng.uniform() * 2 - 1) * 600e3, rng), 0, 40, 25, rng), rng() % 8000, true));
        check("gated 40 us / 1 ms", run(front(gated(kGenMs, 40e-6, 1e-3, 1e3, rng), 0, 30, 25, rng), rng() % 8000, true));
        check("bursts 70 us / 5 ms", run(front(gated(kGenMs, (67 + 12 * rng.uniform()) * 1e-6, 5e-3, 2e3, rng), 0, 30, 25, rng), rng() % 8000, true));
        check("Wi-Fi OFDM", run(front(wifi_ofdm(kGenMs, 0.5, rng), (rng.uniform() * 2 - 1) * 8e6, 20, 25, rng), rng() % 8000, true));
        check("DECT GFSK", run(front(gfsk_bursts(kGenMs, 1.152e6, 0.5, 424, 10e-3 / 12, rng), 0, 20, 25, rng), rng() % 8000, true));
        check("BLE GFSK", run(front(gfsk_bursts(kGenMs, 1e6, 0.5, 300, 0.6e-3, rng), 0, 20, 25, rng), rng() % 8000, true));
    }
    CHECK(total == t * 14);
    CHECK(names == 0);
}

TEST_CASE("nr15: a DSS carrier (LTE and an NR SS block in one slice) is LTE, with the NR note, never NR") {
    int lte_named = 0, notes = 0;
    for (int s = 0; s < trials(4); s++) {
        Rng rng(8500 + s);
        LteParams lp;
        lp.ms = kNrGenMs;
        lp.nid2 = s % 3;
        lp.nrb = 50;
        lp.load = 0.3;
        NrSsbParams np;
        np.ms = kNrGenMs;
        np.load = 0;
        np.nid2 = (s + 1) % 3;
        np.period_ms = 20;
        np.t_burst_ms = 1 + (rng() % 8);
        auto a = lte(lp, rng);
        auto b = nr_ssb(np, rng);
        shift(b, 100e3 * (static_cast<int>(rng() % 6) - 3) + 50e3, kFsGen);
        for (size_t i = 0; i < a.size() && i < b.size(); i++) a[i] += b[i] * 0.7;
        const Result r = run(front(a, 0, 15, 25, rng), start_with_burst(np.t_burst_ms, rng), true);
        CHECK_FALSE(sigdet::lte::is_nr15(r));
        lte_named += sigdet::lte::is_lte(r) ? 1 : 0;
        notes += sigdet::lte::nr15_with_lte(r) ? 1 : 0;
        CHECK((!sigdet::lte::nr15_with_lte(r) || sigdet::lte::is_lte(r)));
    }
    CHECK(lte_named == trials(4));
    MESSAGE("DSS: LTE named " << lte_named << ", NR note " << notes);
}

TEST_CASE("nr15: the NR search leaves every LTE result as it was") {
    static const int nrbs[6] = {6, 15, 25, 50, 75, 100};
    for (int s = 0; s < trials(6); s++) {
        Rng rng(8700 + s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = s % 3;
        p.nrb = nrbs[s % 6];
        p.load = (s % 5) * 0.25;
        p.tdd = (s % 4) == 3;
        const auto iq = front(lte(p, rng), ((s % 7) - 3) * 100e3 + (rng.uniform() * 2 - 1) * 6000, 3 + 17 * rng.uniform(), 25, rng);
        const size_t st = rng() % 8000;
        const Result a = run(iq, st, false);
        const Result b = run(iq, st, true);
        CHECK(same_lte(a, b));
        CHECK(a.nr_done == 0);
    }
}

/* On the air (700 MHz, v31) a confirming park placed an LTE carrier 3 subcarriers (45 kHz) off: a Zadoff-Chu
 * alias that also lands on key A's symbol grid. An LTE centre is on the 100 kHz raster: of the moves within
 * half the best, the one on it is the place. Here a copy of the cell 45 kHz up, as strong, makes that alias. */
TEST_CASE("lte: a whole-subcarrier alias as strong as the cell does not move the centre off the raster") {
    int named = 0;
    for (int s = 0; s < trials(6); s++) {
        Rng rng(4400 + 3 * s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = 0;
        p.nrb = 25;
        p.load = 0.3;
        auto x = lte(p, rng);
        auto y = x;
        shift(y, 45e3, kFsGen);
        for (size_t i = 0; i < x.size(); i++) x[i] = x[i] * 0.8 + y[i];
        shift(x, (rng.uniform() * 2 - 1) * 1500, kFsGen);
        const double ps = mean_power(fpga_to_192(x));
        add_noise(x, ps / 100 * 16.0, rng);
        const Result r = run(to_int8(fpga_to_192(x), 25, rng), rng() % 8000);
        if (!sigdet::lte::is_lte(r)) continue;
        named++;
        CHECK(r.raster == 0);
        CHECK(r.cfo_10hz <= 750);
        CHECK(r.cfo_10hz >= -750);
    }
    CHECK(named >= trials(6) / 2);
}

/* On the air (v33) a scan park 0.7 MHz above a named carrier found the carrier's PSS root 37 subcarriers
 * (555 kHz) above it, 45 kHz off the raster, and a park 0.6 MHz above agreed: a second "LTE" at the wrong
 * frequency. The root's sequence moved by d subcarriers matches itself moved in time by (u d mod 63) / 63 of
 * a symbol: roots 29 / 34 at d = +-37 (u d = -+2 mod 63: 4 samples, inside the cyclic prefix), root 25 at
 * d = +-33, +-40, +-47, +-53 among others; the pattern test, normalised by the window's own energy, passes on
 * the ~10..30 subcarriers still in common while the carrier's own PSS lies outside the park's +-300 kHz search.
 * Here the M0's sequence (a scan park, adopt, the parks on the pending place, verdict) beside a carrier at
 * 2000.0 MHz, every root, the carrier 0.6..0.9 MHz from the scan park on either side: named at the carrier
 * or not at all, never elsewhere. */
TEST_CASE("lte: parks beside a carrier (its Zadoff-Chu aliases in the park): named at the carrier or not at all") {
    using namespace sigdet::ltecand;
    constexpr uint32_t kCarrier = 2000000; /* kHz */
    static const int offs[4] = {-900, -600, 700, 800}; /* the carrier from the scan park (kHz) */
    int right = 0, wrong = 0, alias_first = 0, n = 0;
    for (int s = 0; s < trials(24); s++) {
        Rng rng(4700 + s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = s % 3;
        p.nrb = (s / 3) % 2 ? 50 : 25;
        p.load = (s / 6) % 2 ? 0.5 : 0.1;
        auto x = lte(p, rng);
        const int off = offs[(s / 12 + s) % 4];
        const double err = (rng.uniform() * 2 - 1) * 1500;
        auto park = [&](uint32_t centre) {
            return run(front(x, (static_cast<double>(kCarrier) - static_cast<double>(centre)) * 1e3 + err, 20, 25, rng), rng() % 8000);
        };
        Table t{};
        uint32_t centre = static_cast<uint32_t>(static_cast<int32_t>(kCarrier) - off);
        Result r = park(centre);
        n++;
        if (!sigdet::lte::is_lte(r)) continue;
        uint32_t at = static_cast<uint32_t>(static_cast<int32_t>(centre) + 100 * r.raster);
        if (at != kCarrier) alias_first++;
        const int k = adopt(t, 0, at);
        REQUIRE(k == 0);
        bool nn = false;
        uint32_t now = 100;
        verdict(t.c[k], true, r.root, at, now, nn);
        for (int q = 0; q < 4 && t.c[k].state == PENDING; q++) {
            REQUIRE(pick_due(t, ++now) == k);
            centre = t.c[k].f_khz;
            r = park(centre);
            at = static_cast<uint32_t>(static_cast<int32_t>(centre) + 100 * r.raster);
            verdict(t.c[k], sigdet::lte::is_lte(r), r.root, at, now, nn);
        }
        if (t.c[k].state != NAMED) continue;
        CHECK(t.c[k].root == p.nid2);
        if (t.c[k].f_khz == kCarrier) {
            right++;
        } else {
            wrong++;
            MESSAGE("named off the carrier: seed " << s << " root " << p.nid2 << " park " << off << " kHz away, named " << static_cast<int32_t>(t.c[k].f_khz - kCarrier) << " kHz from it");
        }
    }
    MESSAGE("beside a carrier: " << right << " named at it, " << wrong << " elsewhere, of " << n << " (" << alias_first << " first parks placed elsewhere)");
    CHECK(wrong == 0);
    CHECK(right >= n / 2);
}

/* The naming rule's raster: a result 45 kHz off the 100 kHz raster (the alias above) names nothing. */
TEST_CASE("lte: a centre off the 100 kHz raster is not named") {
    Result r;
    r.samples = 96000;
    r.key_a = 1;
    r.key_b = 1;
    r.root = 2;
    r.cfo_10hz = -4514;
    CHECK_FALSE(sigdet::lte::is_lte(r));
    r.cfo_10hz = 500; /* 5 kHz: a 13-subcarrier alias's place (the next park's search reaches the carrier) */
    CHECK(sigdet::lte::is_lte(r));
    r.cfo_10hz = -sigdet::lte::kRasterTol10Hz;
    CHECK(sigdet::lte::is_lte(r));
    r.cfo_10hz = sigdet::lte::kRasterTol10Hz + 1;
    CHECK_FALSE(sigdet::lte::is_lte(r));
}

/* A park that finds a PSS another candidate's named carrier holds: within 100 kHz (any root) the same carrier;
 * the same root within kAliasKhz (60 subcarriers, rounded to the park's grid) its alias; never a second name. */
TEST_CASE("lte: a PSS within an alias's reach of a named carrier with its root is that carrier's") {
    using namespace sigdet::ltecand;
    Table t{};
    const uint32_t f[2] = {2000000, 2010000};
    merge(t, 0, f, 2);
    REQUIRE(t.n == 2);
    bool nn = false;
    verdict(t.c[0], true, 2, 2000000, 10, nn);
    verdict(t.c[0], true, 2, 2000000, 14, nn);
    REQUIRE(t.c[0].state == NAMED);
    CHECK(named_elsewhere(t, 1, 2, 2000600)); /* 37 subcarriers, on the park's grid */
    CHECK(named_elsewhere(t, 1, 2, 1999100)); /* 60 */
    CHECK(named_elsewhere(t, 1, 0, 2000100)); /* the same carrier, whatever the root */
    CHECK_FALSE(named_elsewhere(t, 1, 1, 2000600)); /* another root: not an alias of it */
    CHECK_FALSE(named_elsewhere(t, 1, 2, 2001100)); /* farther than any alias: another carrier */
    CHECK_FALSE(named_elsewhere(t, 0, 2, 2000600)); /* the named candidate itself */
    t.c[0].state = PENDING;
    CHECK_FALSE(named_elsewhere(t, 1, 2, 2000600)); /* only a named one holds its aliases */
}

TEST_CASE("nr15: the sync raster, the NR candidates and their two-park name") {
    using namespace sigdet::ltecand;
    /* N x 1200 kHz + 50 / 150 / 250 kHz below 3 GHz; the SS block inside the line's span */
    const uint32_t lo = 1900000, hi = 2000000;
    CHECK(nr_raster_ok(1620 * 1200 + 50, lo, hi));
    CHECK(nr_raster_ok(1620 * 1200 + 150, lo, hi));
    CHECK(nr_raster_ok(1620 * 1200 + 250, lo, hi));
    CHECK_FALSE(nr_raster_ok(1620 * 1200 + 350, lo, hi));
    CHECK_FALSE(nr_raster_ok(1620 * 1200 + 1150, lo, hi));
    CHECK_FALSE(nr_raster_ok(1620 * 1200 + 70, lo, hi));
    CHECK_FALSE(nr_raster_ok(1584 * 1200 + 50, lo, hi)); /* its SS block reaches below lo */
    CHECK_FALSE(nr_raster_ok(2600 * 1200 + 50, 3000000, 3200000)); /* above 3 GHz: the 1.44 MHz raster (30 kHz) */
    CHECK(nr30_raster_ok(3000000 + 1440 * 600, 3800000, 3950000));
    CHECK_FALSE(nr30_raster_ok(3000000 + 1440 * 600 + 720, 3800000, 3950000));
    CHECK_FALSE(nr30_raster_ok(3000000 + 1440 * 556, 3800000, 3950000)); /* its SS block reaches below lo */
    CHECK(nr30_raster_ok(2079 * 1200 + 150, 2490000, 2690000));
    /* a park's SS block: adopted, pending; parks without one (half the parks at 20 ms) are no evidence against */
    Table t{};
    const uint32_t ss = 1620 * 1200 + 150;
    const int i = adopt_nr(t, 0, ss);
    REQUIRE(i == 0);
    bool nn = false;
    verdict_nr(t.c[i], NR_SEEN, 2, ss, 100, nn);
    CHECK(t.c[i].state == PENDING);
    CHECK(pick_due_nr(t, 101) == i);
    verdict_nr(t.c[i], NR_NONE, 0, 0, 104, nn);
    verdict_nr(t.c[i], NR_NONE, 0, 0, 108, nn);
    CHECK(t.c[i].state == PENDING);
    verdict_nr(t.c[i], NR_SEEN, 2, ss, 112, nn);
    CHECK(t.c[i].state == NAMED);
    CHECK(nn);
    /* named: due again after kNrRefreshS, sooner after a park without it; kNrNamedMiss such parks drop it */
    CHECK(pick_due_nr(t, 112 + kNrRefreshS - 1) == -1);
    CHECK(pick_due_nr(t, 112 + kNrRefreshS) == i);
    verdict_nr(t.c[i], NR_NONE, 0, 0, 140, nn);
    CHECK(pick_due_nr(t, 140 + kNrRetryS) == i);
    for (int k = 1; k < kNrNamedMiss; k++) verdict_nr(t.c[i], NR_NONE, 0, 0, 150 + k, nn);
    CHECK(t.c[i].state == IDLE);
    /* a pending one: another SS block once moves it, twice drops it; kNrPendMiss parks without drop it */
    const int j = adopt_nr(t, 0, ss + 1200);
    REQUIRE(j == 1);
    verdict_nr(t.c[j], NR_SEEN, 1, ss + 1200, 200, nn);
    verdict_nr(t.c[j], NR_SEEN, 0, ss + 1200, 204, nn);
    CHECK(t.c[j].state == PENDING);
    CHECK(t.c[j].root == 0);
    verdict_nr(t.c[j], NR_SEEN, 1, ss + 1200, 208, nn);
    CHECK(t.c[j].state == IDLE);
    CHECK_FALSE(nn);
    verdict_nr(t.c[j], NR_SEEN, 1, ss + 1200, 210, nn);
    for (int k = 0; k < kNrPendMiss; k++) verdict_nr(t.c[j], NR_NONE, 0, 0, 212 + k, nn);
    CHECK(t.c[j].state == IDLE);
    /* an LTE PSS in a park on it: the carrier is LTE */
    verdict_nr(t.c[j], NR_SEEN, 1, ss + 1200, 300, nn);
    verdict_nr(t.c[j], NR_LTE, 0, 0, 304, nn);
    CHECK(t.c[j].state == IDLE);
    /* DSS: an LTE candidate pending or named within kDssKhz */
    Table l{};
    const int c = adopt(l, 0, ss + 5000);
    CHECK_FALSE(lte_near(l, ss)); /* idle */
    l.c[c].state = PENDING;
    CHECK(lte_near(l, ss));
    CHECK_FALSE(lte_near(l, ss + 5000 + kDssKhz + 100));
    CHECK(t.c[0].slot != t.c[1].slot);
    /* one candidate an SS_REF, whichever line found it */
    CHECK(adopt_nr(t, 1, ss + 1200) == j);
    /* a live candidate before an idle one at the same SS_REF */
    t.c[0].f_khz = ss + 2400; /* idle (dropped above) */
    t.c[j].f_khz = ss + 2400;
    t.c[j].state = PENDING;
    CHECK(adopt_nr(t, 0, ss + 2400) == j);
}

/* A named NR candidate's list entry (60 s, sigdet_model.hpp) is refreshed by every park that leaves it named: an
 * SS burst every 20 ms is in a 10.33 ms capture about half the time, so sightings alone can be more than 60 s
 * apart while the candidate stays named (seen on the air: the entry lapsed and was announced again about once a
 * minute). Parks when due (pick_due_nr), each taking 5 s with another line's park between NR parks; the SS block
 * caught in about half of them, at most three misses in a row. */
TEST_CASE("nr15: a named candidate's list entry outlives the parks that miss its SS burst") {
    using namespace sigdet::ltecand;
    Table t{};
    const uint32_t ss = 1620 * 1200 + 150;
    const int i = adopt_nr(t, 0, ss);
    REQUIRE(i == 0);
    bool nn = false;
    verdict_nr(t.c[i], NR_SEEN, 1, ss, 100, nn);
    verdict_nr(t.c[i], NR_SEEN, 1, ss, 106, nn);
    REQUIRE(t.c[i].state == NAMED);
    Rng rng(9900);
    uint32_t now = 106, seen_at = 106, parked_at = 106, max_seen = 0, max_parked = 0;
    int misses = 0;
    while (now < 106 + 7200) {
        now += 5; /* another line's turn */
        if (pick_due_nr(t, now) != i) continue;
        now += 5; /* the park */
        const bool caught = misses >= 3 || (rng() & 1);
        misses = caught ? 0 : misses + 1;
        verdict_nr(t.c[i], caught ? NR_SEEN : NR_NONE, 1, caught ? ss : 0, now, nn);
        REQUIRE(t.c[i].state == NAMED);
        max_parked = std::max(max_parked, now - parked_at);
        parked_at = now; /* the entry is refreshed: the park left it named */
        if (caught) {
            max_seen = std::max(max_seen, now - seen_at);
            seen_at = now;
        }
    }
    MESSAGE("named NR: sightings up to " << max_seen << " s apart, parks up to " << max_parked << " s apart");
    CHECK(max_seen > kListS); /* refreshed only on a sighting, the entry would lapse */
    CHECK(max_parked < kListS);
}

/* ------------------------------------------------------------------------------------------- NR, 30 kHz SCS */
TEST_CASE("nr30: named at the park's centre, cases B and C, any load and PSS index") {
    int named = 0, n = 0;
    for (int s = 0; s < trials(10); s++) {
        Rng rng(9300 + s);
        NrSsbParams p;
        p.ms = kNrGenMs;
        p.mu = 1;
        p.nrb = (s % 2) ? 51 : 65;
        p.load = (s % 3) * 0.5;
        p.nid2 = s % 3;
        p.nid1 = (41 * s) % 336;
        p.ss_k = (s % 5) * 6 - 12;
        p.period_ms = 20;
        p.t_burst_ms = 1 + (s % 8);
        p.nssb = (s & 1) ? 8 : 4;
        p.case_b = (s % 4) == 3;
        const double cfo = (rng.uniform() * 2 - 1) * 1500;
        const double snr = 3 + 17 * rng.uniform();
        auto x = nr_ssb(p, rng);
        if (s & 1) x = multipath(x, 2.0, rng);
        const auto iq = front(x, -p.ss_k * 30e3 + cfo, snr, 12 + 20 * rng.uniform(), rng);
        const Result r = run(iq, start_with_burst(p.t_burst_ms, rng), Analyser::kNr30);
        n++;
        CHECK_FALSE(sigdet::lte::is_nr15(r));
        CHECK_FALSE(sigdet::lte::is_lte(r));
        if (sigdet::lte::is_nr30(r)) {
            named++;
            CHECK(r.nr_root == p.nid2);
            CHECK(r.nr_sc == 0);
        } else {
            MESSAGE("missed: seed " << s << " a30=" << int(r.a30_key) << " pk " << r.a30_pk_x10 << " pass=" << int(r.nr_pass) << " pss " << r.nr_pss_milli << " sss " << r.nr_sss_milli << " snr " << snr);
        }
    }
    CHECK(named >= n - n / 5); /* >= 80 % at 3..20 dB */
}

TEST_CASE("nr30: never named between bursts, on NR15, LTE or anything else") {
    int names = 0, total = 0;
    auto check = [&](const char* what, const Result& r) {
        total++;
        if (sigdet::lte::is_nr30(r) || sigdet::lte::is_nr15(r)) {
            names++;
            MESSAGE("wrong NR name: " << what);
        }
    };
    for (int s = 0; s < trials(2); s++) {
        Rng rng(9500 + s);
        {
            NrSsbParams p;
            p.ms = kNrGenMs;
            p.mu = 1;
            p.nrb = 51;
            p.load = 0.5;
            p.nid2 = s % 3;
            p.t_burst_ms = 1 + (rng() % 8);
            const auto iq = front(nr_ssb(p, rng), 0, 15, 25, rng);
            check("NR30, between bursts", run(iq, static_cast<size_t>((p.t_burst_ms + 22.6) * 1920), Analyser::kNr30));
        }
        {
            NrSsbParams p;
            p.ms = kGenMs;
            p.mu = 0;
            p.nrb = 52;
            p.load = rng.uniform();
            p.nid2 = s % 3;
            p.ss_k = static_cast<int>(rng() % 21) - 10;
            p.period_ms = 5;
            check("NR15 SS blocks", run(front(nr_ssb(p, rng), -p.ss_k * 15e3 + (static_cast<int>(rng() % 3) - 1) * 30e3, 15, 25, rng), rng() % 8000, Analyser::kNr30));
        }
        {
            LteParams p;
            p.ms = kGenMs;
            p.nid2 = s % 3;
            p.nrb = 50;
            p.load = 0.5;
            check("LTE", run(front(lte(p, rng), 0, 15, 25, rng), rng() % 8000, Analyser::kNr30));
            p.load = 0;
            check("LTE idle", run(front(lte(p, rng), 0, 10, 25, rng), rng() % 8000, Analyser::kNr30));
            p.sync = false;
            p.load = 0.5;
            check("LTE without PSS/SSS", run(front(lte(p, rng), 0, 20, 25, rng), rng() % 8000, Analyser::kNr30));
        }
        {
            std::vector<cd> x(static_cast<size_t>(kGenMs * 30720), cd{0, 0});
            add_noise(x, 1, rng);
            check("noise", run(to_int8(fpga_to_192(x), 4 + 25 * rng.uniform(), rng), rng() % 8000, Analyser::kNr30));
        }
        check("cw", run(front(gated(kGenMs, 1, 1, (rng.uniform() * 2 - 1) * 600e3, rng), 0, 40, 25, rng), rng() % 8000, Analyser::kNr30));
        check("gated 40 us / 1 ms", run(front(gated(kGenMs, 40e-6, 1e-3, 1e3, rng), 0, 30, 25, rng), rng() % 8000, Analyser::kNr30));
        check("Wi-Fi OFDM", run(front(wifi_ofdm(kGenMs, 0.5, rng), (rng.uniform() * 2 - 1) * 8e6, 20, 25, rng), rng() % 8000, Analyser::kNr30));
        check("BLE GFSK", run(front(gfsk_bursts(kGenMs, 1e6, 0.5, 300, 0.6e-3, rng), 0, 20, 25, rng), rng() % 8000, Analyser::kNr30));
        check("DECT GFSK", run(front(gfsk_bursts(kGenMs, 1.152e6, 0.5, 424, 10e-3 / 12, rng), 0, 20, 25, rng), rng() % 8000, Analyser::kNr30));
    }
    CHECK(total == trials(2) * 11);
    CHECK(names == 0);
}

TEST_CASE("nr30: the 30 kHz search leaves every LTE result as it was") {
    for (int s = 0; s < trials(3); s++) {
        Rng rng(9700 + s);
        LteParams p;
        p.ms = kGenMs;
        p.nid2 = s % 3;
        p.nrb = 25 + 25 * (s % 3); /* 25, 50, 75 (SIGDET_LTE_LONG=1 runs s to 29) */
        p.load = 0.3;
        const auto iq = front(lte(p, rng), ((s % 7) - 3) * 100e3, 12, 25, rng);
        const size_t st = rng() % 8000;
        CHECK(same_lte(run(iq, st, 0), run(iq, st, Analyser::kNr30)));
    }
}
