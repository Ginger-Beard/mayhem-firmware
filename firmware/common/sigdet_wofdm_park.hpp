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

/* Wi-Fi OFDM park of the Signature Detect app (PSDO MODE_WOFDM, HackRF Pro):
 * what the M4 sends after one park on a 20 MHz channel, and the rule that
 * names it. The analyser is baseband/sigdet_wofdm.hpp. Counts only: the
 * L-SIG's rate (a histogram) and length (a sum); no MAC header, address or
 * frame content is ever demodulated. */

#ifndef __SIGDET_WOFDM_PARK_HPP__
#define __SIGDET_WOFDM_PARK_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace wofdm {

constexpr uint32_t kSampleRate = 20000000;
constexpr uint16_t kMinBoth = 2; /* bursts with the STF key and a valid L-SIG a park names */

struct Result {
    uint32_t samples{0};
    uint32_t floor{0};       /* the gate's floor (16-sample block power) */
    uint16_t drops{0};       /* DMA buffers lost during the park (stage B overruns them; counted, not fatal) */
    uint16_t bursts{0};      /* gate starts with a snapshot */
    uint16_t busy{0};        /* starts while a snapshot waited, or after kMaxAnalyses (skipped) */
    uint16_t torn{0};        /* snapshots abandoned for a lost DMA buffer */
    uint16_t stf_fail{0};    /* snapshots analysed whose STF key failed */
    uint16_t stf_hist[4]{};  /* lag-16 correlation of the analysed bursts: <0.5, 0.5-0.75, 0.75-0.9, >=0.9 */
    uint16_t stf_ok{0};      /* key 1 */
    uint16_t sig_seen{0};    /* SIGNAL symbols decoded (after key 1) */
    uint16_t sig_ok{0};      /* key 2: valid L-SIG */
    uint16_t sig_bad{0};
    uint16_t rate_hist[8]{}; /* valid L-SIGs by rate: 6, 9, 12, 18, 24, 36, 48, 54 Mb/s */
    uint32_t len_sum{0};     /* their LENGTH fields, summed */
    uint16_t dist_hist[8]{}; /* decoded SIGNAL symbols by re-encoding distance 0..7 (of 48) */
    int16_t cfo_hz{0};       /* the last valid burst's frequency offset */
    uint16_t pad{0};
    uint32_t cycles{0};
};

/* Named on kMinBoth valid L-SIGs that are at least half of the SIGNAL symbols decoded (a random symbol is
 * a valid L-SIG about once in ~1,000: rate 8/16, reserved, parity, tail 6 bits, the distance). */
inline bool is_wifi_ofdm(const Result& r) {
    return r.sig_ok >= kMinBoth && 2u * r.sig_ok >= r.sig_seen;
}

}  // namespace wofdm
}  // namespace sigdet

#endif /*__SIGDET_WOFDM_PARK_HPP__*/
