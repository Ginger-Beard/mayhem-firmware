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

/* Signature Detect's verification parks (verify=mod): the verdicts and the
 * report PSDM's verifier (baseband/sigdet_verify.hpp) sends the app in a
 * SignatureDetectVerifyMessage. Shared by both cores; no code. */

#ifndef __SIGDET_VFY_HPP__
#define __SIGDET_VFY_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet {
namespace vfy {

enum Verdict : uint8_t {
    V_NOSIG = 0, /* nothing over the noise during the park: no verdict */
    V_MOD,       /* something modulated: verify=mod passes */
    V_CARRIER,   /* a bare line: a spur, a comb tooth, an idle carrier */
    V_PULSED,    /* a gated or keyed line (a comb gated by a beacon) */
    V_MAINS,     /* a line frequency-modulated by mains hum */
    V_LINES,     /* several steady lines of similar power in the width */
    V_IMPULSE,   /* clicks */
    V_COUNT
};

/* Report::flags */
enum : uint8_t {
    F_BURSTY = 0x01,  /* bursts (check 2's blocks) */
    F_BURSTY1 = 0x02, /* on in < 90 % of the frames (check 1) */
    F_MAINS50 = 0x04, /* the mains count is of 50 Hz */
    F_HAVE2 = 0x08,   /* the check 2 features (kappa, mains, c3, lines) were computed */
};

constexpr uint32_t kMaxMs = 1000;
constexpr uint32_t kDefaultMs = 300;

struct Report {
    uint8_t verdict{V_NOSIG};
    uint8_t check1{V_NOSIG}; /* V_NOSIG, V_MOD or V_CARRIER */
    uint8_t r{0};            /* CIC decimation */
    uint8_t flags{0};
    uint16_t frames{0};
    uint16_t ms{0};
    uint16_t fon_milli{0}, bon_milli{0};
    int16_t snr_band_cdb{0}, snr_line_cdb{0}, contrast_cdb{0}, lines_cdb{0};
    int16_t nf_cdb{0}; /* noise per bin, dB of the 4-sum units' power (relative: for comparing parks) */
    int16_t c1_milli{0}, c1k_milli{0}, amcorr_milli{0}, lfsd_milli{0};
    int16_t cv_milli{0}, wander_centi{0}, kappa_centi{0}, c3_milli{0};
    uint16_t side_milli{0};
    uint16_t bursts{0}, burst_ms10{0}, period_ms10{0}, period_cv_milli{0};
    uint8_t mains_n{0};
};

}  // namespace vfy
}  // namespace sigdet

#endif /*__SIGDET_VFY_HPP__*/
