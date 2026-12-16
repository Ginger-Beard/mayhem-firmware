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

/* DECT (ETSI EN 300 175) as the Signature Detect app tells it: the class word
 * RX,dect hands the DECT 6.0 band to the pattern receiver (PSDT
 * MODE_GFSK_PATTERN), which runs the same 4-samples-a-bit GFSK front end as
 * for 1 Mb/s links at 4.608 Msps (1.152 Mb/s x 4). Two keys, both required:
 *
 *  1. The frame: the S-field (16 bit preamble + 16 bit sync, base RFP
 *     AAAA E98A, handset PP 5555 1675: the complement) with at most one wrong
 *     bit, then the 64 bit A-field whose R-CRC must check (CRC-16,
 *     x^16 + x^10 + x^8 + x^7 + x^3 + 1, zero start, over the 48 header and
 *     tail bits, its last bit inverted). The M4 checks the CRC and sends no
 *     A-field bits on (the tail carries the base's identity: never kept).
 *  2. The TDMA: two CRC-valid bursts of one dwell are a whole number of slots
 *     apart (480 bits = 416.7 us = 1920 samples; a frame, 10 ms, is 24 slots).
 *     Bursts of unsynchronised transmitters are not, so every pair is tried.
 *
 * A noise sync with at most one wrong bit in 32 comes about once in 30 s of
 * dwell (33 / 2^32 per test, 4.6 M tests a second), and then passes the CRC
 * once in 65536: no rule fires on a chance hit, and the slot pair is a second,
 * independent test on top. A wrongly assumed polarity shows as a CRC that
 * checks only on the inverted A-field (counted apart, never named).
 *
 * Header only, integer, no ChibiOS: the host tests use it as it is. */

#ifndef __SIGDET_DECT_HPP__
#define __SIGDET_DECT_HPP__

#include <cstddef>
#include <cstdint>

namespace sigdet::dect {

constexpr uint32_t kSampleRate = 4608000; /* 4 samples a bit at 1.152 Mb/s */
constexpr uint32_t kSfieldRfp = 0xAAAAE98Au;
constexpr uint32_t kSfieldPp = 0x55551675u;
constexpr uint8_t kSfieldBits = 32;
constexpr uint8_t kSfieldErrors = 1;
constexpr uint8_t kAfieldBits = 64;
constexpr uint32_t kSlotSamples = 1920;   /* 480 bits */
constexpr uint32_t kFrameSamples = 46080; /* 24 slots, 10 ms */
/* A pair is a whole number of slots apart within this (samples; a bit is 4):
 * the hit position is good to a sample, both clocks to some 10 ppm (0.5
 * samples a frame). */
constexpr uint32_t kSlotTolSamples = 3;
/* Pairs further apart than this are not tried (a dwell is shorter anyway). */
constexpr uint32_t kMaxPairSamples = 8 * kFrameSamples;

/* DECT 6.0 (FCC part 15 subpart D, 1920-1930 MHz): the five carriers, kHz. */
constexpr uint32_t kUsCarriersKhz[] = {1921536, 1923264, 1924992, 1926720, 1928448};
constexpr size_t kUsCarriers = sizeof(kUsCarriersKhz) / sizeof(kUsCarriersKhz[0]);

/* R-CRC of an A-field (64 bits, the first bit received in bit 63). */
constexpr uint16_t rcrc(uint64_t afield) {
    uint32_t r = 0;
    for (int i = 63; i >= 16; i--) {
        const uint32_t b = static_cast<uint32_t>(afield >> i) & 1u;
        const uint32_t fb = ((r >> 15) & 1u) ^ b;
        r = (r << 1) & 0xFFFFu;
        if (fb) r ^= 0x0589u;
    }
    return static_cast<uint16_t>(r ^ 1u);
}

enum Check : uint8_t {
    CHECK_NONE = 0, /* not a DECT dwell */
    CHECK_OK = 1,   /* R-CRC good as received */
    CHECK_INV = 2,  /* good only with every bit inverted (polarity the other way) */
    CHECK_BAD = 3,
};

constexpr Check check_afield(uint64_t afield) {
    if (rcrc(afield) == static_cast<uint16_t>(afield)) return CHECK_OK;
    const uint64_t inv = ~afield;
    if (rcrc(inv) == static_cast<uint16_t>(inv)) return CHECK_INV;
    return CHECK_BAD;
}

/* Slot test of one dwell: the end samples of its CRC-valid bursts (the
 * demodulator's sample count, wrapping). */
class SlotPairs {
   public:
    static constexpr size_t kKeep = 8;

    void reset() {
        n_ = 0;
        pairs_ = 0;
    }

    /* A CRC-valid burst; returns the pairs it makes with the ones before. */
    uint32_t add(uint32_t end_sample) {
        uint32_t made = 0;
        for (size_t i = 0; i < n_; i++) {
            const uint32_t d = end_sample - at_[i];
            if (d == 0 || d > kMaxPairSamples) continue;
            const uint32_t k = (d + kSlotSamples / 2) / kSlotSamples;
            const uint32_t whole = k * kSlotSamples;
            const uint32_t off = d > whole ? d - whole : whole - d;
            if (k >= 1 && off <= kSlotTolSamples) made++;
        }
        if (n_ < kKeep)
            at_[n_++] = end_sample;
        else
            at_[(end_sample / kSlotSamples) % kKeep] = end_sample; /* full: replace one, any */
        pairs_ += made;
        return made;
    }

    uint32_t pairs() const { return pairs_; }
    size_t bursts() const { return n_; }

   private:
    uint32_t at_[kKeep]{};
    size_t n_{0};
    uint32_t pairs_{0};
};

} /* namespace sigdet::dect */

#endif /*__SIGDET_DECT_HPP__*/
