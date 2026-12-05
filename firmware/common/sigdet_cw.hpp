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

/* Morse test and Morse-to-text of the Signature Detect fox hunt (PSDM with
 * FLAG_MORSE, baseband/sigdet_morse.hpp): the codes both sides share (the
 * M4's SignatureDetectMorseMessage, the app's Fox Hunt line, the Morse view
 * and the log). Header only, no ChibiOS (host tested). */

#ifndef __SIGDET_CW_HPP__
#define __SIGDET_CW_HPP__

#include <cstdint>

namespace sigdet {
namespace cw {

/* What the signal at the target looks like (SignatureDetectMorseMessage::verdict). */
enum Verdict : uint8_t {
    V_OFF = 0,     /* the test is not running (no report yet) */
    V_NONE = 1,    /* nothing narrow keyed or voice-like near the target */
    V_UNKNOWN = 2, /* a signal, but none of the below (data modes, fading, too few marks yet) */
    V_STEADY = 3,  /* narrow and on all the time: a carrier, or a constant envelope data mode */
    V_VOICE = 4,   /* wideband, syllable-like level changes: SSB or AM voice (or music) */
    V_MORSE = 5,   /* on-off keyed with Morse timing: two mark lengths ~1:3, gaps 1:3:7 */
    V_COUNT
};

/* The first Morse criterion that failed (the log's cw_why; 0 = all passed). */
enum Why : uint8_t {
    WHY_OK = 0,
    WHY_WEAK,        /* mark level < 8 dB over the noise in the tracked bin */
    WHY_IDLE,        /* no mark for a while */
    WHY_FEW,         /* fewer than 12 marks in the last 20 s */
    WHY_ONE_LEN,     /* the marks are not two lengths 1.8..5 apart, each used */
    WHY_SPREAD,      /* too many marks away from both lengths */
    WHY_SPEED,       /* dot length outside 24..300 ms (50..4 wpm) */
    WHY_GAPS,        /* the gaps are not 1 / 3 / 7 dots */
    WHY_FLAT,        /* the level wanders within the marks (flutter, fading carrier) */
    WHY_FSK,         /* another tone comes on when this one goes off (FSK) */
    WHY_WIDE,        /* what keys with it is not narrow (voice, data) */
    WHY_UNDECODABLE, /* too many patterns not in the code table */
    WHY_COUNT
};

/* Decoded character flags (SignatureDetectMorseMessage::cflags). */
enum CharFlag : uint8_t {
    C_SURE = 0,    /* every element and gap clear, and the verdict is Morse */
    C_UNSURE = 1,  /* shown dim: an element or gap near a boundary, or the verdict not (yet) Morse */
    C_UNKNOWN = 2, /* a pattern not in the code table: '*' */
};

/* SignatureDetectMorseMessage::flags */
constexpr uint8_t FLAG_KEY = 0x01;    /* key down at the report */
constexpr uint8_t FLAG_LOCKED = 0x02; /* the speed is known (two mark lengths seen) */

constexpr uint32_t kMaxKhz = 30000;  /* the app asks for the test below 30 MHz only */
constexpr char kUnknownChar = '*';

/* For the log (no spaces, no commas). */
inline const char* verdict_key(uint8_t v) {
    static constexpr const char* k[V_COUNT] = {"off", "none", "unknown", "steady", "voice", "morse"};
    return v < V_COUNT ? k[v] : "off";
}

/* For the screen, after "CW test: ". */
inline const char* verdict_text(uint8_t v) {
    static constexpr const char* k[V_COUNT] = {"waiting", "nothing", "unknown", "steady", "voice-like", "Morse"};
    return v < V_COUNT ? k[v] : "waiting";
}

inline const char* why_key(uint8_t w) {
    static constexpr const char* k[WHY_COUNT] = {"ok", "weak", "idle", "few", "one_len", "spread", "speed", "gaps", "flat", "fsk", "wide", "undecodable"};
    return w < WHY_COUNT ? k[w] : "?";
}

} /* namespace cw */
} /* namespace sigdet */

#endif /*__SIGDET_CW_HPP__*/
