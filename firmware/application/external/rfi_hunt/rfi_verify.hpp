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

/* "Verify" of the RFI Hunt Characterise screen: is the target a real signal
 * on the air or a product of the receiver itself? Integer only (host tested).
 *
 * Gain step: the LNA (before the mixer) is stepped by one real step: 8 dB on
 * the HackRF One, 16-17 dB between the HackRF Pro's three settings
 * (rfi_gain.hpp lna_db; the caller passes the real change). A signal on the
 * air follows one for one; a third-order product of two strong signals in the
 * front end moves about three times as much; a spur made after the LNA (clock
 * lines, the ADC) hardly moves. Judged on the level over the noise floor, so
 * the floor's own move does not count.
 * LO shift: the target is measured in two sweeps whose tune frequencies
 * differ (it sits at different places in the tuned slice). A signal on the
 * air keeps its absolute frequency and level; a receiver product tied to the
 * LO moves or vanishes.
 * Clipping during either test spoils it (overload makes products of its own). */

#ifndef __RFI_VERIFY_HPP__
#define __RFI_VERIFY_HPP__

#include <cstddef>
#include <cstdint>

namespace ui::external_app::rfi_hunt {

enum class StepVerdict : uint8_t {
    None,
    Weak,     /* under 6 dB over the floor: no verdict */
    Linear,   /* follows the gain: on the air */
    Im3,      /* ~3x: intermodulation in the front end */
    Internal, /* ~0: made after the LNA */
    Unclear,
    Clipped,
};

/* d_level: level change (cdB) for a gain change d_gain (cdB, non-zero);
 * snr: the smaller level over the floor of the two measurements (the caller
 * passes 0 when it has none: no verdict). */
inline StepVerdict classify_gain_step(int32_t d_level, int32_t d_gain, int32_t snr_cdb, uint32_t clip) {
    if (clip) return StepVerdict::Clipped;
    if (!d_gain) return StepVerdict::None;
    if (snr_cdb < 600) return StepVerdict::Weak;
    const int32_t ratio = d_level * 100 / d_gain; /* x100 */
    if (ratio >= 65 && ratio <= 140) return StepVerdict::Linear;
    if (ratio >= 220 && ratio <= 380) return StepVerdict::Im3;
    if (ratio > -30 && ratio < 30) return StepVerdict::Internal;
    return StepVerdict::Unclear;
}

enum class LoVerdict : uint8_t {
    None,
    Weak,
    Stays, /* same frequency and level: on the air */
    Moves, /* tied to the LO: a receiver product */
};

/* Levels and peak positions (Hz) at the target in the two sweeps; point_hz:
 * the sweep's point spacing. Both sweeps must have the target 6 dB over the
 * floor (2026-12-04 field logs: with only one over it, "moves" came at
 * 3.8 / 5.1 dB and "stays" at 5.9 dB, and one target got both verdicts
 * 10 s apart). */
inline LoVerdict classify_lo_shift(int32_t level_a, int32_t level_b, int64_t peak_a_hz, int64_t peak_b_hz, uint32_t point_hz, int32_t snr_a, int32_t snr_b) {
    if (snr_a < 600 || snr_b < 600) return LoVerdict::Weak;
    const int32_t dl = level_a - level_b;
    const int64_t df = peak_a_hz - peak_b_hz;
    const int64_t tol = static_cast<int64_t>(point_hz) * 3 / 2;
    if ((dl < 0 ? -dl : dl) <= 400 && (df < 0 ? -df : df) <= tol) return LoVerdict::Stays;
    return LoVerdict::Moves;
}

inline const char* step_verdict_text(StepVerdict v) {
    switch (v) {
        case StepVerdict::Weak:
            return "too weak to judge";
        case StepVerdict::Linear:
            return "follows gain: real";
        case StepVerdict::Im3:
            return "3x: front-end IM";
        case StepVerdict::Internal:
            return "no move: internal";
        case StepVerdict::Unclear:
            return "unclear";
        case StepVerdict::Clipped:
            return "clipped: invalid";
        default:
            return "-";
    }
}

inline const char* lo_verdict_text(LoVerdict v) {
    switch (v) {
        case LoVerdict::Weak:
            return "too weak to judge";
        case LoVerdict::Stays:
            return "stays: real";
        case LoVerdict::Moves:
            return "moves: receiver";
        default:
            return "-";
    }
}

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_VERIFY_HPP__*/
