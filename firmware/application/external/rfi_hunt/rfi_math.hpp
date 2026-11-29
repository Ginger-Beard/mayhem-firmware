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

/* Integer helpers of the RFI Hunt app: square roots, log2 / 2^x in Q8,
 * sine / cosine in Q14 and atan2 in tenths of a degree. No floating point,
 * no UI or ChibiOS (host tested). Angles are bearings: tenths of a degree
 * clockwise from north, 0..3599; x is east, y is north. */

#ifndef __RFI_MATH_HPP__
#define __RFI_MATH_HPP__

#include <cstddef>
#include <cstdint>

namespace ui::external_app::rfi_hunt {

constexpr int32_t kQ14 = 16384;

inline uint32_t isqrt64(uint64_t v) {
    uint64_t r = 0, bit = static_cast<uint64_t>(1) << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return static_cast<uint32_t>(r);
}

/* log2(x) in Q8 (x >= 1; 0 for x == 0), error < 0.01. */
inline int32_t log2_q8(uint32_t x) {
    /* log2(1 + i / 16) x 256, i = 0..16 */
    static constexpr uint16_t kFrac[17] = {0, 22, 44, 63, 82, 100, 118, 134, 150, 165, 179, 193, 207, 220, 232, 244, 256};
    if (!x) return 0;
    int32_t msb = 31;
    while (!(x & 0x80000000u)) {
        x <<= 1;
        msb--;
    }
    /* x is now 1.f in Q31: 4 bits of index, 27 of interpolation */
    const uint32_t f = (x >> 27) & 15;
    const uint32_t rem = (x >> 19) & 0xFF;
    const int32_t a = kFrac[f], b = kFrac[f + 1];
    return msb * 256 + a + ((b - a) * static_cast<int32_t>(rem) >> 8);
}

/* 2^(q / 256) for q in Q8, q >= 0, result < 2^31 (q < 31 * 256). */
inline uint32_t exp2_q8(int32_t q) {
    /* 2^(i / 16) x 65536, i = 0..16 */
    static constexpr uint32_t kPow[17] = {65536, 68438, 71468, 74632, 77936, 81386, 84990, 88752, 92682,
                                          96785, 101070, 105545, 110218, 115098, 120194, 125515, 131072};
    if (q < 0) return 0;
    const int32_t i = q >> 8;
    const uint32_t f = static_cast<uint32_t>(q & 0xFF);
    const uint32_t a = kPow[f >> 4], b = kPow[(f >> 4) + 1];
    const uint32_t m = a + ((b - a) * (f & 15) >> 4); /* 1.x in Q16 */
    return i >= 16 ? m << (i - 16) : m >> (16 - i);
}

/* Power ratio in centi-dB -> linear, Q8 (1.0 = 256), for 0 <= cdb <= 6000. */
inline uint32_t cdb_to_lin_q8(int32_t cdb) {
    if (cdb <= 0) return 256;
    if (cdb > 6000) cdb = 6000;
    /* 2^(cdb * log2(10) / 1000) = 2^(cdb * 0.0033219); in Q8 of the exponent:
     * cdb * 0.850 (3483 / 4096), plus 8 for the Q8 result. */
    return exp2_q8(static_cast<int32_t>((static_cast<int64_t>(cdb) * 3483) >> 12) + 8 * 256);
}

/* Linear Q8 -> centi-dB (10 log10 (lin / 256)). */
inline int32_t lin_q8_to_cdb(uint32_t lin) {
    if (!lin) return -12000;
    /* 1000 log10(x) = 301.03 log2(x); log2 in Q8: x 301.03 / 256 = 1.17590 (4816 / 4096) */
    return static_cast<int32_t>((static_cast<int64_t>(log2_q8(lin) - 8 * 256) * 4816) >> 12);
}

/* sin of a bearing angle (tenths of a degree, any value), Q14. */
inline int32_t isin_d10(int32_t a) {
    /* sin(i degrees) x 16384, i = 0..90 */
    static constexpr int16_t kSin[91] = {
        0, 286, 572, 857, 1143, 1428, 1713, 1997, 2280, 2563, 2845, 3126, 3406, 3686, 3964, 4240,
        4516, 4790, 5063, 5334, 5604, 5872, 6138, 6402, 6664, 6924, 7182, 7438, 7692, 7943, 8192,
        8438, 8682, 8923, 9162, 9397, 9630, 9860, 10087, 10311, 10531, 10749, 10963, 11174, 11381, 11585,
        11786, 11982, 12176, 12365, 12551, 12733, 12911, 13085, 13255, 13421, 13583, 13741, 13894, 14044, 14189,
        14330, 14466, 14598, 14726, 14849, 14968, 15082, 15191, 15296, 15396, 15491, 15582, 15668, 15749, 15826,
        15897, 15964, 16026, 16083, 16135, 16182, 16225, 16262, 16294, 16322, 16344, 16362, 16374, 16382, 16384};
    a %= 3600;
    if (a < 0) a += 3600;
    int32_t sign = 1;
    if (a >= 1800) {
        a -= 1800;
        sign = -1;
    }
    if (a > 900) a = 1800 - a;
    const int32_t i = a / 10, f = a % 10;
    const int32_t v = kSin[i] + (i < 90 ? (kSin[i + 1] - kSin[i]) * f / 10 : 0);
    return sign * v;
}
inline int32_t icos_d10(int32_t a) {
    return isin_d10(a + 900);
}

/* atan2 as a bearing: the angle of (east, north) clockwise from north,
 * tenths of a degree 0..3599 (0 for 0, 0). Error < 0.1 degree. */
inline int32_t bearing_d10(int64_t east, int64_t north) {
    /* atan(i / 32) in tenths of a degree, i = 0..32 */
    static constexpr int16_t kAtan[33] = {0, 18, 36, 54, 71, 89, 106, 123, 140, 157, 174, 190, 206, 221, 236, 251,
                                          266, 280, 294, 307, 320, 333, 345, 357, 369, 380, 391, 402, 412, 422, 432, 441, 450};
    if (!east && !north) return 0;
    const uint64_t ax = east < 0 ? static_cast<uint64_t>(-east) : static_cast<uint64_t>(east);
    const uint64_t ay = north < 0 ? static_cast<uint64_t>(-north) : static_cast<uint64_t>(north);
    const bool swap = ax > ay;
    const uint64_t num = swap ? ay : ax, den = swap ? ax : ay;
    /* t = num / den in [0, 1], Q12 */
    const uint32_t t = static_cast<uint32_t>((num << 12) / den);
    const uint32_t i = t >> 7, f = t & 127;
    int32_t ang;
    if (i >= 32)
        ang = 450;
    else
        ang = kAtan[i] + ((kAtan[i + 1] - kAtan[i]) * static_cast<int32_t>(f) >> 7);
    /* ang: angle off the north (or east, if swapped) axis within the octant */
    int32_t from_north = swap ? 900 - ang : ang; /* angle of (ax, ay) from north toward east */
    if (east >= 0 && north >= 0) return from_north % 3600;
    if (east >= 0 && north < 0) return 1800 - from_north;
    if (east < 0 && north < 0) return 1800 + from_north;
    return (3600 - from_north) % 3600;
}

/* Signed difference b - a of two bearings, -1800..1799. */
inline int32_t bearing_diff_d10(int32_t a, int32_t b) {
    int32_t d = (b - a) % 3600;
    if (d < -1800) d += 3600;
    if (d >= 1800) d -= 3600;
    return d;
}

inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Lat / lon (1e-7 degree) to metres east / north of an origin: an
 * equirectangular projection, good to well under 1 % within a few km. */
class LocalFrame {
   public:
    void set_origin(int32_t lat_e7, int32_t lon_e7) {
        lat0_ = lat_e7;
        lon0_ = lon_e7;
        /* cos(lat) in Q14 (tenths of a degree in, rounded) */
        cos_q14_ = icos_d10(static_cast<int32_t>((static_cast<int64_t>(lat_e7) + (lat_e7 >= 0 ? 500000 : -500000)) / 1000000));
        set_ = true;
    }
    bool valid() const { return set_; }
    int32_t lat0() const { return lat0_; }
    int32_t lon0() const { return lon0_; }
    /* 1e-7 degree of latitude = 0.0111319 m: x 11132 / 1e6 */
    int32_t north_m(int32_t lat_e7) const {
        return static_cast<int32_t>((static_cast<int64_t>(lat_e7) - lat0_) * 11132 / 1000000);
    }
    int32_t east_m(int32_t lon_e7) const {
        int64_t d = static_cast<int64_t>(lon_e7) - lon0_;
        if (d > 1800000000) d -= 3600000000LL;
        if (d < -1800000000) d += 3600000000LL;
        return static_cast<int32_t>(d * 11132 / 1000000 * cos_q14_ / kQ14);
    }
    int32_t lat_e7(int32_t north) const { return lat0_ + static_cast<int32_t>(static_cast<int64_t>(north) * 1000000 / 11132); }
    int32_t lon_e7(int32_t east) const {
        const int32_t c = cos_q14_ > 16 ? cos_q14_ : 16;
        return lon0_ + static_cast<int32_t>(static_cast<int64_t>(east) * kQ14 / c * 1000000 / 11132);
    }

   private:
    int32_t lat0_{0}, lon0_{0};
    int32_t cos_q14_{kQ14};
    bool set_{false};
};

} /* namespace ui::external_app::rfi_hunt */

#endif /*__RFI_MATH_HPP__*/
