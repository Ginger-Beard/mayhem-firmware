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

/* Host tests of the Signature Detect Wi-Fi OFDM park (baseband/sigdet_wofdm.hpp):
 * 802.11a/g bursts built to the standard (STF, LTF, SIGNAL encoded with the
 * K = 7 code and interleaved; the encoder checked against the standard's
 * worked example), with multipath, noise and a frequency offset, at 20 Msps
 * int8 in 2048-sample DMA buffers as the image gets them. Valid L-SIGs must
 * decode with the right rate; nothing else may name: noise, CW, 802.11b DSSS,
 * GFSK, LTE, NR, gated carriers, and OFDM bursts whose SIGNAL symbol is
 * random (the STF key alone must not name). */

#include "sigdet_wofdm.hpp"
#include "sigdet_ofdm_synth.hpp"
#include "doctest.h"

#include <memory>
#include <vector>

namespace {

using namespace synth;
using sigdet::wofdm::Analyser;
using sigdet::wofdm::Result;

Analyser& wan() {
    static std::unique_ptr<Analyser> a{new Analyser()};
    return *a;
}

/* buffers of 2048 as the DMA gives them; stage B between buffers, as the image runs it */
Result park(const std::vector<int8_t>& iq, uint32_t samples) {
    Analyser& a = wan();
    a.begin(samples);
    const size_t n = iq.size() / 2;
    const int8_t* prev = nullptr;
    for (size_t at = 0; at + 2048 <= n; at += 2048) {
        if (a.pending()) a.step();
        const bool done = a.feed(iq.data() + 2 * at, 2048, prev, 2048);
        prev = iq.data() + 2 * at;
        if (done) break;
    }
    if (a.pending()) a.step();
    return a.result();
}

std::vector<int8_t> front20(std::vector<cd> x, double f_off, double snr_db, double rms, Rng& rng, bool mp = false) {
    if (mp) {
        std::vector<cd> y(x);
        const double a = 0.4;
        for (size_t i = 3; i < x.size(); i++) y[i] += x[i - 3] * cd{a * 0.6, a * 0.8};
        x.swap(y);
    }
    shift(x, f_off, 20e6, rng.uniform() * 6.28);
    /* the signal's power while on: the bursts' mean over the on samples */
    double s = 0;
    size_t on = 0;
    for (const auto& v : x)
        if (std::norm(v) > 0) {
            s += std::norm(v);
            on++;
        }
    const double ps = on ? s / static_cast<double>(on) : 1.0;
    add_noise(x, ps / std::pow(10, snr_db / 10), rng);
    return to_int8(x, rms, rng);
}

}  // namespace

TEST_CASE("wofdm: the SIGNAL encoder is the standard's (IEEE 802.11 worked example: 36 Mb/s, 100 bytes)") {
    const auto b = lsig_bits(0b1011, 100);
    const char* want_bits = "101100010011000000000000";
    for (int i = 0; i < 24; i++) CHECK(b[i] == want_bits[i] - '0');
    const auto c = conv_encode(b);
    const char* want = "110100011010000100000010001111100111000000000000";
    for (int i = 0; i < 48; i++) CHECK(c[i] == want[i] - '0');
}

TEST_CASE("wofdm: legal L-SIGs decode, with their rates") {
    int ok_parks = 0;
    for (int s = 0; s < 8; s++) {
        Rng rng(700 + s);
        const auto x = wifi_stream(40, 0.3, rng);
        const auto iq = front20(x, (rng.uniform() * 2 - 1) * 40e3, 12 + 15 * rng.uniform(), 15 + 25 * rng.uniform(), rng, s & 1);
        const Result r = park(iq, 40 * 20000);
        MESSAGE("seed " << s << " bursts " << r.bursts << " stf " << r.stf_ok << " sig " << r.sig_ok << "/" << r.sig_seen << " busy " << r.busy);
        CHECK(r.bursts >= 3);
        CHECK(r.sig_bad <= r.sig_seen / 4 + 1);
        CHECK(r.sig_seen + r.stf_fail <= Analyser::kMaxAnalyses);
        ok_parks += sigdet::wofdm::is_wifi_ofdm(r) ? 1 : 0;
    }
    CHECK(ok_parks == 8);
}

TEST_CASE("wofdm: nothing else names") {
    int names = 0, total = 0;
    auto check = [&](const char* what, const std::vector<int8_t>& iq, Rng&) {
        const Result r = park(iq, 40 * 20000);
        total++;
        if (sigdet::wofdm::is_wifi_ofdm(r)) {
            names++;
            MESSAGE("wrong name: " << what << " sig_ok " << r.sig_ok << " stf " << r.stf_ok);
        }
    };
    for (int s = 0; s < 4; s++) {
        Rng rng(900 + s);
        {
            std::vector<cd> x(800000);
            add_noise(x, 1, rng);
            check("noise", to_int8(x, 5 + 20 * rng.uniform(), rng), rng);
        }
        {
            /* bursty noise: the gate opens, no STF */
            std::vector<cd> x(800000);
            for (size_t i = 0; i < x.size(); i++)
                if ((i / 4000) % 3 == 1) x[i] = rng.cnormal(1.0);
            check("noise bursts", front20(x, 0, 20, 25, rng), rng);
        }
        check("cw", front20(resample(gated(40, 1, 1, 1.3e6, rng), kFsGen, 20e6, 9e6, 16), 0, 30, 25, rng), rng);
        check("gated", front20(resample(gated(40, 100e-6, 1e-3, 0.3e6, rng), kFsGen, 20e6, 9e6, 16), 0, 30, 25, rng), rng);
        check("802.11b DSSS", front20(dsss_stream(40, rng), 0, 20, 25, rng), rng);
        check("BLE GFSK", front20(resample(gfsk_bursts(40, 1e6, 0.5, 300, 0.6e-3, rng), kFsGen, 20e6, 9e6, 16), 2e6, 20, 25, rng), rng);
        {
            LteParams p;
            p.ms = 42;
            p.nrb = 100;
            check("LTE 20 MHz", front20(resample(lte(p, rng), kFsGen, 20e6, 9.5e6, 16), 0, 20, 25, rng), rng);
        }
        {
            NrParams p;
            p.ms = 42;
            p.mu = 1;
            p.nrb = 51;
            check("NR 30 kHz", front20(resample(nr(p, rng), kFsGen, 20e6, 9.5e6, 16), 0, 20, 25, rng), rng);
        }
        /* OFDM bursts with a random SIGNAL symbol: the STF key alone must not name */
        check("OFDM, SIGNAL random", front20(wifi_stream(40, 0.3, rng, true), 0, 20, 25, rng), rng);
    }
    CHECK(total == 36);
    CHECK(names == 0);
}
